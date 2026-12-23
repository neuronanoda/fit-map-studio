#!/usr/bin/env python3
"""
标准 Garmin/ANT+ FIT (Protocol 2.0) 运动测试数据生成与校验脚本（零第三方依赖）

功能：
1. 严格遵循 Garmin FIT 2.0 二进制协议编码（14 字节文件头 + Header CRC-16 + File CRC-16）。
2. 完整写入标准消息序列：
   file_id -> file_creator -> device_info -> event(start) -> record(×N)
   -> event(stop_all) -> lap(×M) -> session -> activity
3. 支持三种路线生成模式：
   - track:     标准 400m 操场椭圆绕圈（可配置中心经纬度、朝向角、顺/逆时针）
   - waypoints: 自定义经纬度折线/闭环（支持 CLI 传入或 JSON/CSV 文件导入）
   - line:      沿指定方位角直线或折返路线
4. 完整包含时间戳、GPS 经纬度、距离、速度/配速、心率、步频、海拔及爬升/下降，
   并自动按分段距离生成 Lap 与 Session 汇总，确保记录与汇总数值严格一致。
5. 内置 `--verify` 校验模式，可解码任意 `.fit` 文件并核验 CRC-16 与字段完整性。

注意：file_id 与 device_info 中的 manufacturer 默认按 FIT 规范填写为 255 (development)，
仅用于开发测试、格式学习与数据可视化验证。
"""

from __future__ import annotations

import argparse
import csv
import dataclasses
import datetime as dt
import json
import math
import random
import struct
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

# =============================================================================
# 1. FIT 协议常量与 CRC-16 实现
# =============================================================================

FIT_EPOCH = dt.datetime(1989, 12, 31, 0, 0, 0, tzinfo=dt.timezone.utc)
SEMICIRCLES_PER_DEGREE = (2 ** 31) / 180.0
EARTH_RADIUS_M = 6371000.0

# FIT 官方 CRC-16 半字节查表
_CRC_TABLE = (
    0x0000, 0xCC01, 0xD801, 0x1400,
    0xF001, 0x3C00, 0x2800, 0xE401,
    0xA001, 0x6C00, 0x7800, 0xB401,
    0x5000, 0x9C01, 0x8801, 0x4400,
)

# FIT 基础数据类型：(type_id, struct_fmt, byte_size, invalid_value)
BASE_TYPES: Dict[str, Tuple[int, str, int, Optional[int]]] = {
    "enum":    (0x00, "B", 1, 0xFF),
    "sint8":   (0x01, "b", 1, 0x7F),
    "uint8":   (0x02, "B", 1, 0xFF),
    "sint16":  (0x83, "h", 2, 0x7FFF),
    "uint16":  (0x84, "H", 2, 0xFFFF),
    "sint32":  (0x85, "i", 4, 0x7FFFFFFF),
    "uint32":  (0x86, "I", 4, 0xFFFFFFFF),
    "string":  (0x07, "s", 1, 0x00),
    "float32": (0x88, "f", 4, None),
    "float64": (0x89, "d", 8, None),
    "uint8z":  (0x0A, "B", 1, 0x00),
    "uint16z": (0x8B, "H", 2, 0x0000),
    "uint32z": (0x8C, "I", 4, 0x00000000),
    "byte":    (0x0D, "B", 1, 0xFF),
}

BASE_TYPE_BY_ID: Dict[int, Tuple[str, str, int, Optional[int]]] = {
    tid: (name, fmt, sz, inv) for name, (tid, fmt, sz, inv) in BASE_TYPES.items()
}

# 常用 Global Message Numbers
MESG_FILE_ID = 0
MESG_SPORT = 12
MESG_SESSION = 18
MESG_LAP = 19
MESG_RECORD = 20
MESG_EVENT = 21
MESG_DEVICE_INFO = 23
MESG_ACTIVITY = 34
MESG_FILE_CREATOR = 49

MESG_NAMES = {
    0: "file_id",
    12: "sport",
    18: "session",
    19: "lap",
    20: "record",
    21: "event",
    23: "device_info",
    34: "activity",
    49: "file_creator",
}

SPORT_ENUMS = {
    "generic": (0, 0),
    "running": (1, 0),
    "trail_running": (1, 3),
    "track_running": (1, 4),
    "cycling": (2, 0),
    "road_cycling": (2, 7),
    "walking": (11, 0),
    "hiking": (17, 0),
}


def fit_crc16(data: bytes, init: int = 0) -> int:
    """计算 Garmin FIT 标准 CRC-16。"""
    crc = init & 0xFFFF
    for byte in data:
        tmp = _CRC_TABLE[crc & 0xF]
        crc = (crc >> 4) & 0x0FFF
        crc = crc ^ tmp ^ _CRC_TABLE[byte & 0xF]

        tmp = _CRC_TABLE[crc & 0xF]
        crc = (crc >> 4) & 0x0FFF
        crc = crc ^ tmp ^ _CRC_TABLE[(byte >> 4) & 0xF]
    return crc & 0xFFFF


def to_fit_timestamp(t: dt.datetime) -> int:
    """将 datetime 转为 FIT epoch (1989-12-31 00:00:00 UTC) 秒数。"""
    if t.tzinfo is None:
        t = t.replace(tzinfo=dt.timezone.utc)
    delta = t.astimezone(dt.timezone.utc) - FIT_EPOCH
    return max(0, int(round(delta.total_seconds())))


def to_fit_local_timestamp(t: dt.datetime) -> int:
    """计算 FIT activity.local_timestamp（UTC 时间戳加上本地时区偏移秒数）。"""
    utc_ts = to_fit_timestamp(t)
    offset = t.utcoffset()
    offset_sec = int(offset.total_seconds()) if offset is not None else 0
    return max(0, utc_ts + offset_sec)


def deg_to_semicircles(deg: float) -> int:
    """十进制度数 -> FIT semicircles (sint32)。"""
    val = int(round(deg * SEMICIRCLES_PER_DEGREE))
    return max(-0x7FFFFFFE, min(0x7FFFFFFE, val))


def encode_altitude_raw(alt_m: float, enhanced: bool = False) -> int:
    """海拔(米) -> FIT 原始值（scale=5, offset=500）。"""
    raw = int(round((alt_m + 500.0) * 5.0))
    upper = 0xFFFFFFFE if enhanced else 0xFFFE
    return max(0, min(upper, raw))


def encode_speed_raw(speed_mps: float, enhanced: bool = False) -> int:
    """速度(m/s) -> FIT 原始值（scale=1000）。"""
    raw = int(round(speed_mps * 1000.0))
    upper = 0xFFFFFFFE if enhanced else 0xFFFE
    return max(0, min(upper, raw))


def encode_distance_raw(dist_m: float) -> int:
    """距离(m) -> FIT 原始值（scale=100）。"""
    return max(0, min(0xFFFFFFFE, int(round(dist_m * 100.0))))


def encode_time_ms(sec: float) -> int:
    """时长(s) -> FIT 原始值（scale=1000）。"""
    return max(0, min(0xFFFFFFFE, int(round(sec * 1000.0))))


def clamp_u8(val: float) -> int:
    return max(0, min(254, int(round(val))))


def clamp_u16(val: float) -> int:
    return max(0, min(65534, int(round(val))))


# =============================================================================
# 2. FIT 2.0 二进制编码器
# =============================================================================

FieldSpec = Tuple[int, str, Optional[int]]  # (field_num, base_type_name, fixed_byte_size_or_None)


class FitEncoder:
    """零依赖 Garmin FIT 2.0 二进制文件编码器（Little-Endian）。"""

    def __init__(self, protocol_version: int = 0x20, profile_version: int = 21178) -> None:
        self.protocol_version = protocol_version
        self.profile_version = profile_version
        self._body = bytearray()
        self._defined: Dict[int, Tuple[int, Tuple[Tuple[int, int, int], ...]]] = {}

    def _pack_field(self, base_type: str, size: int, value: Any) -> bytes:
        _, fmt, unit_size, invalid = BASE_TYPES[base_type]
        if base_type == "string":
            raw = (str(value) if value is not None else "").encode("utf-8")
            # 确保以 NUL 结尾并定长填充
            if len(raw) >= size:
                raw = raw[: max(0, size - 1)] + b"\x00"
            else:
                raw = raw + b"\x00" * (size - len(raw))
            return raw

        if value is None:
            if invalid is None:
                return b"\x00" * size
            value = invalid

        if size == unit_size:
            return struct.pack(f"<{fmt}", value)
        raise ValueError(f"Unsupported array field size={size} for type={base_type}")

    def write_message(
        self,
        local_mesg_num: int,
        global_mesg_num: int,
        schema: Sequence[FieldSpec],
        values: Dict[int, Any],
    ) -> None:
        """写入一条 FIT 数据消息；如局部定义有变则自动先写入 Definition Message。"""
        if not (0 <= local_mesg_num <= 15):
            raise ValueError("local_mesg_num must be in 0..15")

        resolved_fields: List[Tuple[int, str, int, int]] = []
        sig_items: List[Tuple[int, int, int]] = []
        for fnum, btype, custom_size in schema:
            tid, _, unit_size, _ = BASE_TYPES[btype]
            fsize = custom_size if custom_size is not None else unit_size
            resolved_fields.append((fnum, btype, fsize, tid))
            sig_items.append((fnum, fsize, tid))

        sig = (global_mesg_num, tuple(sig_items))
        if self._defined.get(local_mesg_num) != sig:
            # Definition Message Header: bit 6 = 1
            self._body.append(0x40 | (local_mesg_num & 0x0F))
            self._body.append(0x00)  # reserved
            self._body.append(0x00)  # architecture: 0 = little endian
            self._body.extend(struct.pack("<H", global_mesg_num))
            self._body.append(len(resolved_fields))
            for fnum, _, fsize, tid in resolved_fields:
                self._body.extend((fnum & 0xFF, fsize & 0xFF, tid & 0xFF))
            self._defined[local_mesg_num] = sig

        # Data Message Header: bit 7 = 0, bit 6 = 0
        self._body.append(local_mesg_num & 0x0F)
        for fnum, btype, fsize, _ in resolved_fields:
            self._body.extend(self._pack_field(btype, fsize, values.get(fnum)))

    def to_bytes(self) -> bytes:
        """封装 14 字节 Header（含 Header CRC）+ 数据体 + 2 字节 File CRC。"""
        data_size = len(self._body)
        header_12 = struct.pack(
            "<BBHI4s",
            14,
            self.protocol_version,
            self.profile_version,
            data_size,
            b".FIT",
        )
        header_crc = fit_crc16(header_12)
        header = header_12 + struct.pack("<H", header_crc)
        payload = header + bytes(self._body)
        file_crc = fit_crc16(payload)
        return payload + struct.pack("<H", file_crc)


# =============================================================================
# 3. 地理几何与路线构建（标准操场 / 自定义路径点 / 直线）
# =============================================================================

def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """计算两个 WGS-84 经纬度点之间的球面距离（米）。"""
    phi1, phi2 = math.radians(lat1), math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlam = math.radians(lon2 - lon1)
    a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2.0) ** 2
    return 2.0 * EARTH_RADIUS_M * math.asin(min(1.0, math.sqrt(a)))


def enu_to_latlon(center_lat: float, center_lon: float, east_m: float, north_m: float) -> Tuple[float, float]:
    """局部东/北偏移（米）转为 WGS-84 经纬度。"""
    dlat = math.degrees(north_m / EARTH_RADIUS_M)
    cos_lat = max(1e-6, math.cos(math.radians(center_lat)))
    dlon = math.degrees(east_m / (EARTH_RADIUS_M * cos_lat))
    return center_lat + dlat, center_lon + dlon


class RouteSampler:
    """按累计距离 s (米) 连续采样路线经纬度的抽象。"""

    def sample(self, dist_m: float) -> Tuple[float, float]:
        raise NotImplementedError


class OvalTrackRoute(RouteSampler):
    """标准田径场椭圆跑道（两段直道 + 两个半圆弯道），支持每圈细微道次与漂移差异。"""

    def __init__(
        self,
        center_lat: float,
        center_lon: float,
        straight_m: float = 84.39,
        radius_m: float = 36.80,
        heading_deg: float = 0.0,
        clockwise: bool = False,
        start_offset_m: float = 0.0,
        lap_variation_m: float = 1.5,
        seed: Optional[int] = 42,
    ) -> None:
        self.center_lat = center_lat
        self.center_lon = center_lon
        self.straight_m = straight_m
        self.radius_m = radius_m
        self.heading_rad = math.radians(heading_deg)
        self.clockwise = clockwise
        self.start_offset_m = start_offset_m
        self.lap_variation_m = max(0.0, float(lap_variation_m))
        self.arc_m = math.pi * radius_m
        self.lap_length_m = 2.0 * straight_m + 2.0 * self.arc_m

        # 预生成平滑控制点（每圈约 5 个横向道次节点 + 慢速二维漂移节点）
        self._knot_spacing = max(20.0, self.lap_length_m / 5.0)
        self._drift_spacing = max(120.0, self.lap_length_m * 1.35)
        self._rng = random.Random((seed if seed is not None else 42) ^ 0x5A17)
        self._lat_knots: List[float] = []
        self._lap_bias: Dict[int, float] = {}
        self._drift_e_knots: List[float] = []
        self._drift_n_knots: List[float] = []

    def _ensure_knots(self, idx: int) -> None:
        v = self.lap_variation_m
        while len(self._lat_knots) <= idx + 1:
            k = len(self._lat_knots)
            lap_idx = int((k * self._knot_spacing) // self.lap_length_m)
            if lap_idx not in self._lap_bias:
                # 每圈独立的细微道次偏好（主要偏向外道 0 ~ 0.75*v，避免切进草坪）
                self._lap_bias[lap_idx] = self._rng.uniform(0.0, 0.75 * v)
            val = self._lap_bias[lap_idx] + self._rng.gauss(0.0, 0.38 * v)
            val = max(-0.22 * v, min(1.35 * v, val))
            self._lat_knots.append(val)

    def _ensure_drift(self, idx: int) -> None:
        v = self.lap_variation_m
        while len(self._drift_e_knots) <= idx + 1:
            self._drift_e_knots.append(max(-0.55 * v, min(0.55 * v, self._rng.gauss(0.0, 0.28 * v))))
            self._drift_n_knots.append(max(-0.55 * v, min(0.55 * v, self._rng.gauss(0.0, 0.28 * v))))

    @staticmethod
    def _cos_interp(a: float, b: float, u: float) -> float:
        w = 0.5 * (1.0 - math.cos(math.pi * u))
        return a + (b - a) * w

    def _sample_variations(self, dist_m: float) -> Tuple[float, float, float]:
        if self.lap_variation_m <= 0.0:
            return 0.0, 0.0, 0.0
        d = max(0.0, dist_m)
        pos = d / self._knot_spacing
        idx = int(pos)
        u = pos - idx
        self._ensure_knots(idx)
        lat_off = self._cos_interp(self._lat_knots[idx], self._lat_knots[idx + 1], u)

        dpos = d / self._drift_spacing
        didx = int(dpos)
        du = dpos - didx
        self._ensure_drift(didx)
        de = self._cos_interp(self._drift_e_knots[didx], self._drift_e_knots[didx + 1], du)
        dn = self._cos_interp(self._drift_n_knots[didx], self._drift_n_knots[didx + 1], du)
        return lat_off, de, dn

    def sample(self, dist_m: float) -> Tuple[float, float]:
        s = (dist_m + self.start_offset_m) % self.lap_length_m
        half_st = self.straight_m / 2.0
        r = self.radius_m

        # 局部坐标系与连续外法向量 (nx, ny)
        if s < self.straight_m:
            x, y = r, -half_st + s
            nx, ny = 1.0, 0.0
        elif s < self.straight_m + self.arc_m:
            theta = (s - self.straight_m) / r  # 0 -> pi
            nx, ny = math.cos(theta), math.sin(theta)
            x, y = r * nx, half_st + r * ny
        elif s < 2.0 * self.straight_m + self.arc_m:
            u = s - (self.straight_m + self.arc_m)
            x, y = -r, half_st - u
            nx, ny = -1.0, 0.0
        else:
            theta = (s - (2.0 * self.straight_m + self.arc_m)) / r  # 0 -> pi
            nx, ny = -math.cos(theta), -math.sin(theta)
            x, y = r * nx, -half_st + r * ny

        # 沿外法向叠加平滑每圈道次微偏（C1 连续，直道与弯道过渡自然）
        lat_off, drift_e, drift_n = self._sample_variations(dist_m)
        x += lat_off * nx
        y += lat_off * ny

        if self.clockwise:
            x = -x

        # 按 heading_deg 顺时针旋转直道主轴（0° 表示直道南北向）
        cos_h = math.cos(self.heading_rad)
        sin_h = math.sin(self.heading_rad)
        east = x * cos_h + y * sin_h + drift_e
        north = -x * sin_h + y * cos_h + drift_n
        return enu_to_latlon(self.center_lat, self.center_lon, east, north)


class PolylineRoute(RouteSampler):
    """基于任意经纬度折线点集的路线采样器（支持闭环循环或折返）。"""

    def __init__(
        self,
        waypoints: Sequence[Tuple[float, float]],
        loop: bool = True,
        out_and_back: bool = False,
    ) -> None:
        if len(waypoints) < 2:
            raise ValueError("waypoints 至少需要 2 个经纬度点")
        pts = list(waypoints)
        if out_and_back:
            pts = pts + list(reversed(pts[:-1]))
        elif loop and haversine_m(*pts[0], *pts[-1]) > 0.5:
            pts.append(pts[0])

        self.pts = pts
        self.cum_dist: List[float] = [0.0]
        for i in range(1, len(pts)):
            seg = haversine_m(*pts[i - 1], *pts[i])
            self.cum_dist.append(self.cum_dist[-1] + seg)

        self.total_len = self.cum_dist[-1]
        if self.total_len <= 0.0:
            raise ValueError("waypoints 总长度必须大于 0")
        self.cyclic = loop or out_and_back

    def sample(self, dist_m: float) -> Tuple[float, float]:
        if self.cyclic:
            s = dist_m % self.total_len
        else:
            s = max(0.0, min(self.total_len, dist_m))

        # 二分查找所属路段
        lo, hi = 0, len(self.cum_dist) - 2
        while lo <= hi:
            mid = (lo + hi) // 2
            if self.cum_dist[mid] <= s <= self.cum_dist[mid + 1]:
                lo = mid
                break
            if s < self.cum_dist[mid]:
                hi = mid - 1
            else:
                lo = mid + 1
        idx = min(lo, len(self.pts) - 2)
        d0, d1 = self.cum_dist[idx], self.cum_dist[idx + 1]
        frac = 0.0 if d1 <= d0 else (s - d0) / (d1 - d0)
        lat = self.pts[idx][0] + (self.pts[idx + 1][0] - self.pts[idx][0]) * frac
        lon = self.pts[idx][1] + (self.pts[idx + 1][1] - self.pts[idx][1]) * frac
        return lat, lon


class LineRoute(RouteSampler):
    """沿指定方位角直线前进（或中点折返）。"""

    def __init__(
        self,
        start_lat: float,
        start_lon: float,
        bearing_deg: float = 0.0,
        total_distance_m: float = 5000.0,
        out_and_back: bool = False,
    ) -> None:
        self.start_lat = start_lat
        self.start_lon = start_lon
        self.bearing_rad = math.radians(bearing_deg)
        self.total_distance_m = total_distance_m
        self.out_and_back = out_and_back

    def sample(self, dist_m: float) -> Tuple[float, float]:
        if self.out_and_back:
            half = self.total_distance_m / 2.0
            s = dist_m if dist_m <= half else max(0.0, self.total_distance_m - dist_m)
        else:
            s = dist_m
        east = s * math.sin(self.bearing_rad)
        north = s * math.cos(self.bearing_rad)
        return enu_to_latlon(self.start_lat, self.start_lon, east, north)


# =============================================================================
# 4. 运动轨迹与生理数据建模 + FIT 组装
# =============================================================================

@dataclasses.dataclass
class ActivityConfig:
    sport: str = "running"
    start_time: dt.datetime = dataclasses.field(
        default_factory=lambda: dt.datetime.now(dt.timezone(dt.timedelta(hours=8))).replace(microsecond=0)
    )
    distance_m: float = 5000.0
    avg_speed_mps: float = 2.778          # 约 6'00"/km
    speed_variation: float = 0.06         # 速度平滑波动幅度比例 (0.06 = ±6%)
    interval_sec: float = 1.0             # 采样间隔（秒）
    lap_distance_m: float = 1000.0        # 自动分段距离（米）；0 表示整次活动合并为 1 个 Lap

    # 生理指标参数
    hr_start: int = 88
    hr_target: int = 152
    hr_max: int = 178
    cadence_spm: int = 170                # 跑步/步行传双脚步频(spm)，骑行传踏频(rpm)
    weight_kg: float = 65.0

    # 海拔参数
    base_altitude_m: float = 25.0
    elevation_amplitude_m: float = 4.0    # 地形起伏幅度（米），平地操场可设 0.5~2.0
    elevation_cycles: float = 2.0         # 全程起伏周期数

    # GPS 微小平滑漂移与随机种子
    gps_jitter_m: float = 0.4
    seed: Optional[int] = 42
    product_name: str = "PyFitGenerator"


@dataclasses.dataclass
class TrackPoint:
    timestamp: dt.datetime
    lat: float
    lon: float
    altitude_m: float
    distance_m: float
    speed_mps: float
    heart_rate: int
    cadence_fit: int  # 写入 FIT 的步频值（跑步为单脚即 spm/2，骑行为 rpm）


def simulate_records(route: RouteSampler, cfg: ActivityConfig) -> List[TrackPoint]:
    """根据路线与参数生成物理自洽的时间序列采样点。"""
    if cfg.distance_m <= 0:
        raise ValueError("distance_m 必须大于 0")
    if cfg.avg_speed_mps <= 0:
        raise ValueError("avg_speed_mps 必须大于 0")
    if cfg.interval_sec <= 0:
        raise ValueError("interval_sec 必须大于 0")

    rng = random.Random(cfg.seed)
    est_duration = cfg.distance_m / cfg.avg_speed_mps

    # 构建时间轴（秒）：当采样间隔 >= 1s 时对齐整秒，确保 FIT uint32 时间戳严格递增且与总时长零误差
    if cfg.interval_sec >= 1.0:
        step_s = max(1, int(round(cfg.interval_sec)))
        total_s = max(step_s, int(round(est_duration)))
        times_s: List[float] = [float(t) for t in range(0, total_s, step_s)]
        if not times_s or times_s[-1] < total_s:
            times_s.append(float(total_s))
    else:
        num_steps = max(2, int(round(est_duration / cfg.interval_sec)))
        dt_u = est_duration / num_steps
        times_s = [i * dt_u for i in range(num_steps + 1)]

    num_pts = len(times_s)
    total_dur = times_s[-1]

    # 1. 生成平滑速度剖面（含每圈独立节奏微差），并按梯形积分归一化使累计距离严格等于 target distance_m
    phase1 = rng.uniform(0, 2 * math.pi)
    phase2 = rng.uniform(0, 2 * math.pi)
    lap_ref = getattr(route, "lap_length_m", 400.0) or 400.0
    est_laps = max(2, int(math.ceil(cfg.distance_m / lap_ref)) + 2)
    lap_pace_biases = [rng.gauss(0.0, 0.45) for _ in range(est_laps)]
    raw_speeds: List[float] = []
    drift = 0.0
    for i, elapsed_s in enumerate(times_s):
        frac = elapsed_s / total_dur if total_dur > 0 else 0.0
        lap_pos = (frac * cfg.distance_m) / lap_ref
        lidx = min(len(lap_pace_biases) - 2, int(lap_pos))
        lu = lap_pos - int(lap_pos)
        lap_bias = lap_pace_biases[lidx] + (lap_pace_biases[lidx + 1] - lap_pace_biases[lidx]) * (
            0.5 * (1.0 - math.cos(math.pi * lu))
        )
        wave = (
            0.5 * math.sin(2 * math.pi * 2.0 * frac + phase1)
            + 0.3 * math.sin(2 * math.pi * 5.0 * frac + phase2)
            + 0.45 * max(-1.2, min(1.2, lap_bias))
        )
        drift = 0.92 * drift + rng.gauss(0.0, 0.15)
        factor = 1.0 + cfg.speed_variation * (0.7 * wave + 0.3 * max(-1.5, min(1.5, drift)))
        raw_speeds.append(max(0.5, cfg.avg_speed_mps * factor))

    raw_dist = sum(
        0.5 * (raw_speeds[i - 1] + raw_speeds[i]) * (times_s[i] - times_s[i - 1])
        for i in range(1, num_pts)
    )
    scale = cfg.distance_m / raw_dist
    speeds = [v * scale for v in raw_speeds]

    # 1.5 若为带每圈道次微偏的操场路线，做一次几何弧长对齐，使实际 GPS 轨迹总长与 distance_m 一致
    s_schedule: List[float] = [0.0]
    for i in range(1, num_pts):
        s_schedule.append(s_schedule[-1] + 0.5 * (speeds[i - 1] + speeds[i]) * (times_s[i] - times_s[i - 1]))
    s_schedule[-1] = cfg.distance_m

    geo_scale = 1.0
    if isinstance(route, OvalTrackRoute) and route.lap_variation_m > 0.0:
        geo_pts = [route.sample(s) for s in s_schedule]
        geo_len = sum(haversine_m(*geo_pts[i - 1], *geo_pts[i]) for i in range(1, num_pts))
        if geo_len > 1.0:
            geo_scale = cfg.distance_m / geo_len

    # 2. 逐点积分生成位置、海拔、心率与步频
    sport_id, _ = SPORT_ENUMS.get(cfg.sport, (1, 0))
    is_cycling = (sport_id == 2)

    points: List[TrackPoint] = []
    hr_curr = float(cfg.hr_start)
    jitter_e, jitter_n = 0.0, 0.0
    alt_phase = rng.uniform(0, 2 * math.pi)

    for i, elapsed_s in enumerate(times_s):
        dt_seg = (times_s[i] - times_s[i - 1]) if i > 0 else 0.0
        cum_dist = s_schedule[i]

        frac = cum_dist / cfg.distance_m
        t = cfg.start_time + dt.timedelta(seconds=elapsed_s)

        lat, lon = route.sample(cum_dist * geo_scale)
        if cfg.gps_jitter_m > 0:
            # 一阶平滑 GPS 漂移（避免折线锯齿）
            jitter_e = 0.85 * jitter_e + rng.gauss(0.0, cfg.gps_jitter_m * 0.45)
            jitter_n = 0.85 * jitter_n + rng.gauss(0.0, cfg.gps_jitter_m * 0.45)
            lat, lon = enu_to_latlon(lat, lon, jitter_e, jitter_n)

        # 平滑海拔曲线
        alt = (
            cfg.base_altitude_m
            + cfg.elevation_amplitude_m * math.sin(2 * math.pi * cfg.elevation_cycles * frac + alt_phase)
            + 0.3 * cfg.elevation_amplitude_m * math.cos(2 * math.pi * (cfg.elevation_cycles * 2.3) * frac)
        )

        # 心率模型：指数热身爬升 + 速度耦合 + 心率漂移（cardiac drift）
        warmup = 1.0 - math.exp(-elapsed_s / 95.0)
        speed_delta = (speeds[i] - cfg.avg_speed_mps) / max(0.5, cfg.avg_speed_mps)
        cardiac_drift = 6.0 * frac
        hr_goal = cfg.hr_start + (cfg.hr_target - cfg.hr_start) * warmup + 18.0 * speed_delta + cardiac_drift
        alpha = min(1.0, max(0.05, dt_seg / 12.0)) if i > 0 else 1.0
        hr_curr = (1.0 - alpha) * hr_curr + alpha * hr_goal + (rng.gauss(0.0, 0.35) if i > 0 else 0.0)
        hr_int = max(45, min(cfg.hr_max, int(round(hr_curr))))

        # 步频/踏频模型
        cad_base = cfg.cadence_spm * (1.0 + 0.15 * speed_delta) + rng.gauss(0.0, 0.8)
        cad_fit = clamp_u8(cad_base if is_cycling else cad_base / 2.0)

        points.append(
            TrackPoint(
                timestamp=t,
                lat=lat,
                lon=lon,
                altitude_m=alt,
                distance_m=cum_dist,
                speed_mps=speeds[i],
                heart_rate=hr_int,
                cadence_fit=cad_fit,
            )
        )

    return points


def _compute_elevation_changes(alts: Sequence[float], threshold_m: float = 0.3) -> Tuple[int, int]:
    """带死区滤波的累计爬升与累计下降计算（米）。"""
    if len(alts) < 2:
        return 0, 0
    ascent = 0.0
    descent = 0.0
    ref = alts[0]
    for a in alts[1:]:
        diff = a - ref
        if diff >= threshold_m:
            ascent += diff
            ref = a
        elif diff <= -threshold_m:
            descent += -diff
            ref = a
    return clamp_u16(ascent), clamp_u16(descent)


def _estimate_calories(sport: str, weight_kg: float, dist_m: float, duration_s: float) -> int:
    dist_km = dist_m / 1000.0
    sport_id, _ = SPORT_ENUMS.get(sport, (1, 0))
    if sport_id == 1:  # running
        kcal = weight_kg * dist_km * 1.036
    elif sport_id == 2:  # cycling
        kcal = weight_kg * (duration_s / 3600.0) * 7.5
    elif sport_id == 11:  # walking
        kcal = weight_kg * dist_km * 0.72
    else:
        kcal = weight_kg * (duration_s / 3600.0) * 6.0
    return clamp_u16(max(1.0, kcal))


def _split_laps(points: Sequence[TrackPoint], lap_distance_m: float) -> List[List[TrackPoint]]:
    """按分段距离切分 Lap 列表，确保相邻 Lap 边界连续。"""
    if lap_distance_m <= 0 or len(points) < 2:
        return [list(points)]

    laps: List[List[TrackPoint]] = []
    start_idx = 0
    next_mark = lap_distance_m

    for i in range(1, len(points)):
        if points[i].distance_m >= next_mark - 1e-6:
            laps.append(list(points[start_idx : i + 1]))
            start_idx = i
            while next_mark <= points[i].distance_m + 1e-6:
                next_mark += lap_distance_m

    if start_idx < len(points) - 1:
        laps.append(list(points[start_idx:]))

    return laps if laps else [list(points)]


def build_fit_bytes(points: Sequence[TrackPoint], cfg: ActivityConfig) -> bytes:
    """将采样点与配置编码为完整标准的 Garmin FIT 2.0 二进制数据。"""
    if len(points) < 2:
        raise ValueError("至少需要 2 个轨迹点才能生成 FIT 活动文件")

    enc = FitEncoder(protocol_version=0x20, profile_version=21178)
    sport_id, sub_sport_id = SPORT_ENUMS.get(cfg.sport, (1, 0))

    start_ts = to_fit_timestamp(points[0].timestamp)
    end_ts = to_fit_timestamp(points[-1].timestamp)
    total_elapsed_s = (points[-1].timestamp - points[0].timestamp).total_seconds()

    # 1. file_id (Global 0)
    pname_size = max(16, len(cfg.product_name.encode("utf-8")) + 1)
    enc.write_message(
        local_mesg_num=0,
        global_mesg_num=MESG_FILE_ID,
        schema=[
            (0, "enum", None),            # type = 4 (activity)
            (1, "uint16", None),          # manufacturer = 255 (development)
            (2, "uint16", None),          # product = 1
            (3, "uint32z", None),         # serial_number
            (4, "uint32", None),          # time_created
            (8, "string", pname_size),    # product_name
        ],
        values={
            0: 4,
            1: 255,
            2: 1,
            3: 100001,
            4: start_ts,
            8: cfg.product_name,
        },
    )

    # 2. file_creator (Global 49)
    enc.write_message(
        local_mesg_num=1,
        global_mesg_num=MESG_FILE_CREATOR,
        schema=[
            (0, "uint16", None),          # software_version
            (1, "uint8", None),           # hardware_version
        ],
        values={0: 100, 1: 1},
    )

    # 3. device_info (Global 23)
    enc.write_message(
        local_mesg_num=2,
        global_mesg_num=MESG_DEVICE_INFO,
        schema=[
            (253, "uint32", None),        # timestamp
            (0, "uint8", None),           # device_index = 0 (creator)
            (2, "uint16", None),          # manufacturer = 255
            (3, "uint32z", None),         # serial_number
            (4, "uint16", None),          # product = 1
            (5, "uint16", None),          # software_version
        ],
        values={
            253: start_ts,
            0: 0,
            2: 255,
            3: 100001,
            4: 1,
            5: 100,
        },
    )

    # 4. event: timer start (Global 21)
    event_schema: List[FieldSpec] = [
        (253, "uint32", None),            # timestamp
        (0, "enum", None),                # event = 0 (timer)
        (1, "enum", None),                # event_type (0=start, 4=stop_all)
        (3, "uint32", None),              # data = 0
        (4, "uint8", None),               # event_group = 0
    ]
    enc.write_message(
        local_mesg_num=3,
        global_mesg_num=MESG_EVENT,
        schema=event_schema,
        values={253: start_ts, 0: 0, 1: 0, 3: 0, 4: 0},
    )

    # 5. record messages (Global 20)
    record_schema: List[FieldSpec] = [
        (253, "uint32", None),            # timestamp
        (0, "sint32", None),              # position_lat
        (1, "sint32", None),              # position_long
        (5, "uint32", None),              # distance (scale 100)
        (2, "uint16", None),              # altitude (scale 5, offset 500)
        (78, "uint32", None),             # enhanced_altitude (scale 5, offset 500)
        (6, "uint16", None),              # speed (scale 1000)
        (73, "uint32", None),             # enhanced_speed (scale 1000)
        (3, "uint8", None),               # heart_rate
        (4, "uint8", None),               # cadence
    ]
    for p in points:
        enc.write_message(
            local_mesg_num=4,
            global_mesg_num=MESG_RECORD,
            schema=record_schema,
            values={
                253: to_fit_timestamp(p.timestamp),
                0: deg_to_semicircles(p.lat),
                1: deg_to_semicircles(p.lon),
                5: encode_distance_raw(p.distance_m),
                2: encode_altitude_raw(p.altitude_m, enhanced=False),
                78: encode_altitude_raw(p.altitude_m, enhanced=True),
                6: encode_speed_raw(p.speed_mps, enhanced=False),
                73: encode_speed_raw(p.speed_mps, enhanced=True),
                3: clamp_u8(p.heart_rate),
                4: clamp_u8(p.cadence_fit),
            },
        )

    # 6. event: timer stop_all (Global 21)
    enc.write_message(
        local_mesg_num=3,
        global_mesg_num=MESG_EVENT,
        schema=event_schema,
        values={253: end_ts, 0: 0, 1: 4, 3: 0, 4: 0},
    )

    # 7. lap messages (Global 19)
    laps = _split_laps(points, cfg.lap_distance_m)
    lap_schema: List[FieldSpec] = [
        (254, "uint16", None),            # message_index
        (253, "uint32", None),            # timestamp (lap end)
        (0, "enum", None),                # event = 9 (lap)
        (1, "enum", None),                # event_type = 1 (stop)
        (2, "uint32", None),              # start_time
        (3, "sint32", None),              # start_position_lat
        (4, "sint32", None),              # start_position_long
        (5, "sint32", None),              # end_position_lat
        (6, "sint32", None),              # end_position_long
        (7, "uint32", None),              # total_elapsed_time (ms)
        (8, "uint32", None),              # total_timer_time (ms)
        (9, "uint32", None),              # total_distance (cm)
        (11, "uint16", None),             # total_calories (kcal)
        (13, "uint16", None),             # avg_speed
        (14, "uint16", None),             # max_speed
        (110, "uint32", None),            # enhanced_avg_speed
        (111, "uint32", None),            # enhanced_max_speed
        (15, "uint8", None),              # avg_heart_rate
        (16, "uint8", None),              # max_heart_rate
        (17, "uint8", None),              # avg_cadence
        (18, "uint8", None),              # max_cadence
        (21, "uint16", None),             # total_ascent (m)
        (22, "uint16", None),             # total_descent (m)
        (24, "enum", None),               # lap_trigger (2=distance, 7=session_end)
        (25, "enum", None),               # sport
        (39, "enum", None),               # sub_sport
        (42, "uint16", None),             # avg_altitude
        (43, "uint16", None),             # max_altitude
        (62, "uint16", None),             # min_altitude
        (112, "uint32", None),            # enhanced_avg_altitude
        (113, "uint32", None),            # enhanced_min_altitude
        (114, "uint32", None),            # enhanced_max_altitude
    ]

    for idx, lap_pts in enumerate(laps):
        l_start, l_end = lap_pts[0], lap_pts[-1]
        l_dur = max(0.001, (l_end.timestamp - l_start.timestamp).total_seconds())
        l_dist = max(0.0, l_end.distance_m - l_start.distance_m)
        l_avg_spd = l_dist / l_dur
        l_max_spd = max(p.speed_mps for p in lap_pts)
        l_hrs = [p.heart_rate for p in lap_pts]
        l_cads = [p.cadence_fit for p in lap_pts]
        l_alts = [p.altitude_m for p in lap_pts]
        l_asc, l_desc = _compute_elevation_changes(l_alts)
        l_avg_alt = sum(l_alts) / len(l_alts)
        l_min_alt, l_max_alt = min(l_alts), max(l_alts)
        is_last = (idx == len(laps) - 1)
        trigger = 7 if (is_last and (cfg.lap_distance_m <= 0 or l_dist < cfg.lap_distance_m * 0.98)) else 2

        enc.write_message(
            local_mesg_num=5,
            global_mesg_num=MESG_LAP,
            schema=lap_schema,
            values={
                254: idx,
                253: to_fit_timestamp(l_end.timestamp),
                0: 9,
                1: 1,
                2: to_fit_timestamp(l_start.timestamp),
                3: deg_to_semicircles(l_start.lat),
                4: deg_to_semicircles(l_start.lon),
                5: deg_to_semicircles(l_end.lat),
                6: deg_to_semicircles(l_end.lon),
                7: encode_time_ms(l_dur),
                8: encode_time_ms(l_dur),
                9: encode_distance_raw(l_dist),
                11: _estimate_calories(cfg.sport, cfg.weight_kg, l_dist, l_dur),
                13: encode_speed_raw(l_avg_spd, enhanced=False),
                14: encode_speed_raw(l_max_spd, enhanced=False),
                110: encode_speed_raw(l_avg_spd, enhanced=True),
                111: encode_speed_raw(l_max_spd, enhanced=True),
                15: clamp_u8(sum(l_hrs) / len(l_hrs)),
                16: clamp_u8(max(l_hrs)),
                17: clamp_u8(sum(l_cads) / len(l_cads)),
                18: clamp_u8(max(l_cads)),
                21: l_asc,
                22: l_desc,
                24: trigger,
                25: sport_id,
                39: sub_sport_id,
                42: encode_altitude_raw(l_avg_alt, enhanced=False),
                43: encode_altitude_raw(l_max_alt, enhanced=False),
                62: encode_altitude_raw(l_min_alt, enhanced=False),
                112: encode_altitude_raw(l_avg_alt, enhanced=True),
                113: encode_altitude_raw(l_min_alt, enhanced=True),
                114: encode_altitude_raw(l_max_alt, enhanced=True),
            },
        )

    # 8. session message (Global 18)
    total_dist = points[-1].distance_m
    avg_spd = total_dist / max(0.001, total_elapsed_s)
    max_spd = max(p.speed_mps for p in points)
    all_hrs = [p.heart_rate for p in points]
    all_cads = [p.cadence_fit for p in points]
    all_alts = [p.altitude_m for p in points]
    all_lats = [p.lat for p in points]
    all_lons = [p.lon for p in points]
    tot_asc, tot_desc = _compute_elevation_changes(all_alts)
    avg_alt = sum(all_alts) / len(all_alts)
    min_alt, max_alt = min(all_alts), max(all_alts)
    tot_kcal = _estimate_calories(cfg.sport, cfg.weight_kg, total_dist, total_elapsed_s)

    enc.write_message(
        local_mesg_num=6,
        global_mesg_num=MESG_SESSION,
        schema=[
            (254, "uint16", None),        # message_index = 0
            (253, "uint32", None),        # timestamp
            (0, "enum", None),            # event = 9 (lap)
            (1, "enum", None),            # event_type = 1 (stop)
            (2, "uint32", None),          # start_time
            (3, "sint32", None),          # start_position_lat
            (4, "sint32", None),          # start_position_long
            (5, "enum", None),            # sport
            (6, "enum", None),            # sub_sport
            (7, "uint32", None),          # total_elapsed_time
            (8, "uint32", None),          # total_timer_time
            (9, "uint32", None),          # total_distance
            (11, "uint16", None),         # total_calories
            (14, "uint16", None),         # avg_speed
            (15, "uint16", None),         # max_speed
            (124, "uint32", None),        # enhanced_avg_speed
            (125, "uint32", None),        # enhanced_max_speed
            (16, "uint8", None),          # avg_heart_rate
            (17, "uint8", None),          # max_heart_rate
            (18, "uint8", None),          # avg_cadence
            (19, "uint8", None),          # max_cadence
            (22, "uint16", None),         # total_ascent
            (23, "uint16", None),         # total_descent
            (25, "uint16", None),         # first_lap_index = 0
            (26, "uint16", None),         # num_laps
            (28, "enum", None),           # trigger = 0 (activity_end)
            (29, "sint32", None),         # nec_lat
            (30, "sint32", None),         # nec_long
            (31, "sint32", None),         # swc_lat
            (32, "sint32", None),         # swc_long
            (49, "uint16", None),         # avg_altitude
            (50, "uint16", None),         # max_altitude
            (71, "uint16", None),         # min_altitude
            (126, "uint32", None),        # enhanced_avg_altitude
            (127, "uint32", None),        # enhanced_min_altitude
            (128, "uint32", None),        # enhanced_max_altitude
        ],
        values={
            254: 0,
            253: end_ts,
            0: 9,
            1: 1,
            2: start_ts,
            3: deg_to_semicircles(points[0].lat),
            4: deg_to_semicircles(points[0].lon),
            5: sport_id,
            6: sub_sport_id,
            7: encode_time_ms(total_elapsed_s),
            8: encode_time_ms(total_elapsed_s),
            9: encode_distance_raw(total_dist),
            11: tot_kcal,
            14: encode_speed_raw(avg_spd, enhanced=False),
            15: encode_speed_raw(max_spd, enhanced=False),
            124: encode_speed_raw(avg_spd, enhanced=True),
            125: encode_speed_raw(max_spd, enhanced=True),
            16: clamp_u8(sum(all_hrs) / len(all_hrs)),
            17: clamp_u8(max(all_hrs)),
            18: clamp_u8(sum(all_cads) / len(all_cads)),
            19: clamp_u8(max(all_cads)),
            22: tot_asc,
            23: tot_desc,
            25: 0,
            26: len(laps),
            28: 0,
            29: deg_to_semicircles(max(all_lats)),
            30: deg_to_semicircles(max(all_lons)),
            31: deg_to_semicircles(min(all_lats)),
            32: deg_to_semicircles(min(all_lons)),
            49: encode_altitude_raw(avg_alt, enhanced=False),
            50: encode_altitude_raw(max_alt, enhanced=False),
            71: encode_altitude_raw(min_alt, enhanced=False),
            126: encode_altitude_raw(avg_alt, enhanced=True),
            127: encode_altitude_raw(min_alt, enhanced=True),
            128: encode_altitude_raw(max_alt, enhanced=True),
        },
    )

    # 9. activity message (Global 34)
    enc.write_message(
        local_mesg_num=7,
        global_mesg_num=MESG_ACTIVITY,
        schema=[
            (253, "uint32", None),        # timestamp
            (0, "uint32", None),          # total_timer_time (ms)
            (1, "uint16", None),          # num_sessions = 1
            (2, "enum", None),            # type = 0 (manual)
            (3, "enum", None),            # event = 26 (activity)
            (4, "enum", None),            # event_type = 1 (stop)
            (5, "uint32", None),          # local_timestamp
        ],
        values={
            253: end_ts,
            0: encode_time_ms(total_elapsed_s),
            1: 1,
            2: 0,
            3: 26,
            4: 1,
            5: to_fit_local_timestamp(points[-1].timestamp),
        },
    )

    return enc.to_bytes()


# =============================================================================
# 5. 内置 FIT 解码与 CRC-16 校验器（方便自检）
# =============================================================================

def verify_fit_file(path: Path) -> Dict[str, Any]:
    """解析并校验任意 .fit 文件的 Header/File CRC 与主要消息内容。"""
    data = path.read_bytes()
    if len(data) < 14 or data[8:12] != b".FIT":
        raise ValueError(f"{path} 不是有效的 .FIT 文件（缺少 '.FIT' 签名）")

    header_size = data[0]
    proto_ver = data[1]
    profile_ver = struct.unpack_from("<H", data, 2)[0]
    data_size = struct.unpack_from("<I", data, 4)[0]

    header_crc_ok: Optional[bool] = None
    header_crc_actual: Optional[int] = None
    header_crc_expected: Optional[int] = None
    if header_size >= 14:
        header_crc_actual = struct.unpack_from("<H", data, 12)[0]
        header_crc_expected = fit_crc16(data[:12])
        header_crc_ok = (header_crc_actual == 0) or (header_crc_actual == header_crc_expected)

    end = header_size + data_size
    if len(data) < end + 2:
        raise ValueError(f"文件长度不足：期望至少 {end + 2} 字节，实际 {len(data)} 字节")

    file_crc_actual = struct.unpack_from("<H", data, end)[0]
    # 根据 FIT 规范：如果 Header CRC 为 0 或有效，均可按主体（或全文件）计算 CRC
    file_crc_expected = fit_crc16(data[header_size:end])
    file_crc_full = fit_crc16(data[:end])
    file_crc_ok = (file_crc_actual == file_crc_expected) or (file_crc_actual == file_crc_full)

    # 解码消息
    pos = header_size
    local_defs: Dict[int, Dict[str, Any]] = {}
    counts: Dict[str, int] = {}
    records: List[Dict[int, Any]] = []
    laps: List[Dict[int, Any]] = []
    sessions: List[Dict[int, Any]] = []
    file_ids: List[Dict[int, Any]] = []

    while pos < end:
        hdr = data[pos]
        pos += 1
        if hdr & 0x80:
            raise ValueError("简化校验器暂未展开压缩时间戳头，标准编码不会产生此类头")
        if hdr & 0x40:
            has_dev = bool(hdr & 0x20)
            lnum = hdr & 0x0F
            arch = data[pos + 1]
            endian = ">" if arch else "<"
            gnum = struct.unpack_from(f"{endian}H", data, pos + 2)[0]
            nfields = data[pos + 4]
            pos += 5
            fdefs = []
            for _ in range(nfields):
                fdefs.append((data[pos], data[pos + 1], data[pos + 2]))
                pos += 3
            dev_skip = 0
            if has_dev:
                ndev = data[pos]
                pos += 1
                for _ in range(ndev):
                    dev_skip += data[pos + 1]
                    pos += 3
            local_defs[lnum] = {"endian": endian, "gnum": gnum, "fields": fdefs, "dev_skip": dev_skip}
        else:
            lnum = hdr & 0x0F
            defn = local_defs[lnum]
            endian = defn["endian"]
            fields: Dict[int, Any] = {}
            for fnum, fsize, btype in defn["fields"]:
                raw = data[pos : pos + fsize]
                pos += fsize
                info = BASE_TYPE_BY_ID.get(btype)
                if not info:
                    continue
                bname, fmt, unit_sz, inv = info
                if bname == "string":
                    fields[fnum] = raw.split(b"\x00", 1)[0].decode("utf-8", errors="replace")
                elif fsize == unit_sz:
                    val = struct.unpack(f"{endian}{fmt}", raw)[0]
                    if inv is None or val != inv:
                        fields[fnum] = val
            pos += defn["dev_skip"]
            gnum = defn["gnum"]
            mname = MESG_NAMES.get(gnum, f"mesg_{gnum}")
            counts[mname] = counts.get(mname, 0) + 1
            if gnum == MESG_RECORD:
                records.append(fields)
            elif gnum == MESG_LAP:
                laps.append(fields)
            elif gnum == MESG_SESSION:
                sessions.append(fields)
            elif gnum == MESG_FILE_ID:
                file_ids.append(fields)

    return {
        "file": str(path),
        "size_bytes": len(data),
        "protocol_version": f"{proto_ver >> 4}.{proto_ver & 0xF}",
        "profile_version": f"{profile_ver // 100}.{profile_ver % 100:02d}",
        "header_crc_ok": header_crc_ok,
        "header_crc": f"0x{header_crc_actual:04X}" if header_crc_actual is not None else None,
        "file_crc_ok": file_crc_ok,
        "file_crc": f"0x{file_crc_actual:04X}",
        "message_counts": counts,
        "file_id": file_ids[0] if file_ids else {},
        "session": sessions[0] if sessions else {},
        "laps_count": len(laps),
        "records_count": len(records),
        "laps": laps,
        "records": records,
    }


def _fmt_fit_ts(ts: Optional[int], tz_hours: int = 8) -> str:
    if ts is None:
        return "N/A"
    t = FIT_EPOCH + dt.timedelta(seconds=ts)
    return t.astimezone(dt.timezone(dt.timedelta(hours=tz_hours))).strftime("%Y-%m-%d %H:%M:%S")


def print_verify_report(info: Dict[str, Any]) -> None:
    print(f"文件: {info['file']} ({info['size_bytes']} 字节)")
    print(
        f"协议: FIT {info['protocol_version']} | Profile {info['profile_version']} | "
        f"Header CRC: {info['header_crc']} ({'OK' if info['header_crc_ok'] else 'FAIL'}) | "
        f"File CRC: {info['file_crc']} ({'OK' if info['file_crc_ok'] else 'FAIL'})"
    )
    print("消息统计:", ", ".join(f"{k}={v}" for k, v in info["message_counts"].items()))
    sess = info["session"]
    if sess:
        dur_s = sess.get(7, 0) / 1000.0
        dist_m = sess.get(9, 0) / 100.0
        spd = sess.get(124, sess.get(14, 0)) / 1000.0
        pace_s = (1000.0 / spd) if spd > 0 else 0
        pace_str = f"{int(pace_s // 60)}'{int(round(pace_s % 60)):02d}\"/km" if spd > 0 else "N/A"
        is_cycling = (sess.get(5) == 2)
        if 18 in sess:
            cad_str = f"{sess[18]} rpm" if is_cycling else f"{sess[18] * 2} spm"
        else:
            cad_str = "N/A"
        alt_str = ""
        if 126 in sess or 49 in sess:
            avg_a = sess.get(126, sess.get(49, 0)) / 5.0 - 500.0
            min_a = sess.get(127, sess.get(71, 0)) / 5.0 - 500.0
            max_a = sess.get(128, sess.get(50, 0)) / 5.0 - 500.0
            alt_str = f" | 海拔 {min_a:.1f}~{max_a:.1f} m (均 {avg_a:.1f} m)"
        print(
            f"起止时间: {_fmt_fit_ts(sess.get(2))} ~ {_fmt_fit_ts(sess.get(253))} (UTC+8)\n"
            f"汇总指标: 距离 {dist_m/1000:.3f} km | 用时 {int(dur_s//60)}分{dur_s%60:04.1f}秒 | "
            f"平均配速 {pace_str} ({spd:.3f} m/s) | 热量 {sess.get(11, 'N/A')} kcal\n"
            f"生理/海拔: 平均心率 {sess.get(16, 'N/A')} / 最大 {sess.get(17, 'N/A')} bpm | "
            f"平均步频/踏频 {cad_str} | 累计爬升 {sess.get(22, 'N/A')} m / 下降 {sess.get(23, 'N/A')} m"
            f"{alt_str} | 分段数 {sess.get(26, info['laps_count'])}"
        )
    if info["laps"]:
        print("分段详情 (Lap):")
        for lap in info["laps"]:
            idx = lap.get(254, "?")
            ldist = lap.get(9, 0) / 100.0
            ldur = lap.get(7, 0) / 1000.0
            lspd = lap.get(110, lap.get(13, 0)) / 1000.0
            lpace = (1000.0 / lspd) if lspd > 0 else 0
            print(
                f"  Lap {idx}: {ldist:7.1f} m | {ldur:6.1f} s | "
                f"配速 {int(lpace//60)}'{int(round(lpace%60)):02d}\"/km | "
                f"均心率 {lap.get(15, '-')} bpm | 爬升 {lap.get(21, 0)} m"
            )


# =============================================================================
# 6. CLI 参数解析与入口
# =============================================================================

def parse_pace(pace_str: str) -> float:
    """将 '5:30' 或 '5\'30' 转为速度 (m/s)。"""
    cleaned = pace_str.strip().replace("'", ":").replace('"', "")
    parts = cleaned.split(":")
    if len(parts) != 2:
        raise ValueError(f"无法解析配速 '{pace_str}'，请使用 mm:ss 格式，例如 5:30")
    total_sec = int(parts[0]) * 60 + float(parts[1])
    if total_sec <= 0:
        raise ValueError("配速必须大于 0")
    return 1000.0 / total_sec


def parse_start_time(s: Optional[str], tz_hours: int) -> dt.datetime:
    tz = dt.timezone(dt.timedelta(hours=tz_hours))
    if not s:
        return dt.datetime.now(tz).replace(microsecond=0)
    parsed = dt.datetime.fromisoformat(s)
    if parsed.tzinfo is None:
        parsed = parsed.replace(tzinfo=tz)
    return parsed


def load_waypoints_from_file(path: Path) -> List[Tuple[float, float]]:
    suffix = path.suffix.lower()
    if suffix == ".json":
        obj = json.loads(path.read_text(encoding="utf-8"))
        pts = obj["waypoints"] if isinstance(obj, dict) else obj
        return [(float(p[0]), float(p[1])) for p in pts]
    if suffix == ".csv":
        res: List[Tuple[float, float]] = []
        with path.open("r", encoding="utf-8-sig", newline="") as f:
            reader = csv.reader(f)
            for row in reader:
                if len(row) < 2:
                    continue
                try:
                    res.append((float(row[0]), float(row[1])))
                except ValueError:
                    continue  # 跳过表头
        return res
    raise ValueError(f"不支持的路径文件格式: {path.suffix}（支持 .json / .csv）")


def parse_waypoints_inline(text: str) -> List[Tuple[float, float]]:
    pts: List[Tuple[float, float]] = []
    for item in text.split(";"):
        item = item.strip()
        if not item:
            continue
        lat_s, lon_s = item.split(",")
        pts.append((float(lat_s.strip()), float(lon_s.strip())))
    return pts


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="标准 Garmin FIT 2.0 运动测试数据生成与校验工具（零第三方依赖）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--verify", type=Path, help="校验并打印指定 .fit 文件内容（指定此项时不生成新文件）")
    p.add_argument("-o", "--output", type=Path, default=Path("sample_run.fit"), help="输出 .fit 文件路径")
    p.add_argument("--sport", choices=sorted(SPORT_ENUMS.keys()), default="running", help="运动类型")
    p.add_argument("--start-time", type=str, default=None, help="开始时间 ISO 格式，例如 2026-06-25T18:59:00")
    p.add_argument("--tz", type=int, default=8, help="本地时区偏移小时数（北京时间=8）")

    # 路线参数
    p.add_argument("--route", choices=["track", "waypoints", "line"], default="track", help="路线模式")
    p.add_argument("--lat", type=float, default=39.904200, help="起点或操场中心纬度")
    p.add_argument("--lon", type=float, default=116.407400, help="起点或操场中心经度")
    p.add_argument("--heading", type=float, default=0.0, help="操场直道朝向或直线方位角（度，0=正北）")
    p.add_argument("--straight", type=float, default=84.39, help="操场单侧直道长度（米）")
    p.add_argument("--radius", type=float, default=36.80, help="操场弯道半径（米，36.80 对应标准 400m 内道）")
    p.add_argument("--lap-variation", type=float, default=1.5, help="操场每圈道次与漂移细微差异幅度（米，0=严格重合）")
    p.add_argument("--clockwise", action="store_true", help="操场顺时针跑（默认逆时针）")
    p.add_argument("--waypoints", type=str, default=None, help="内联路径点: 'lat1,lon1;lat2,lon2;...'")
    p.add_argument("--waypoints-file", type=Path, default=None, help="从 JSON 或 CSV 文件读取路径点")
    p.add_argument("--out-and-back", action="store_true", help="折返路线（用于 line 或 waypoints 模式）")
    p.add_argument("--no-loop", action="store_true", help="waypoints 模式不自动闭环循环")

    # 运动指标
    p.add_argument("--distance", type=float, default=5000.0, help="目标总距离（米）")
    p.add_argument("--pace", type=str, default="6:00", help="平均配速（mm:ss/km，例如 5:30）")
    p.add_argument("--speed", type=float, default=None, help="平均速度（m/s；若指定则优先于 --pace）")
    p.add_argument("--speed-variation", type=float, default=0.06, help="速度平滑波动幅度比例")
    p.add_argument("--interval", type=float, default=1.0, help="采样时间间隔（秒）")
    p.add_argument("--lap-distance", type=float, default=1000.0, help="自动分段 Lap 距离（米，0=不分段）")

    # 心率 / 步频 / 海拔 / 随机性
    p.add_argument("--hr-start", type=int, default=88, help="起始心率 (bpm)")
    p.add_argument("--hr-target", type=int, default=152, help="稳态目标心率 (bpm)")
    p.add_argument("--hr-max", type=int, default=178, help="最大心率上限 (bpm)")
    p.add_argument("--cadence", type=int, default=170, help="步频 spm（骑行时为踏频 rpm）")
    p.add_argument("--weight", type=float, default=65.0, help="体重（kg，用于估算热量）")
    p.add_argument("--altitude", type=float, default=25.0, help="基准海拔（米）")
    p.add_argument("--elev-amp", type=float, default=3.0, help="海拔起伏幅度（米）")
    p.add_argument("--elev-cycles", type=float, default=2.0, help="海拔起伏周期数")
    p.add_argument("--gps-jitter", type=float, default=0.4, help="GPS 平滑抖动幅度（米，0=无抖动）")
    p.add_argument("--seed", type=int, default=42, help="随机种子（保证结果可复现）")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)

    if args.verify:
        info = verify_fit_file(args.verify)
        print_verify_report(info)
        return 0 if (info["header_crc_ok"] and info["file_crc_ok"]) else 1

    avg_speed = args.speed if args.speed is not None else parse_pace(args.pace)
    cfg = ActivityConfig(
        sport=args.sport,
        start_time=parse_start_time(args.start_time, args.tz),
        distance_m=args.distance,
        avg_speed_mps=avg_speed,
        speed_variation=args.speed_variation,
        interval_sec=args.interval,
        lap_distance_m=args.lap_distance,
        hr_start=args.hr_start,
        hr_target=args.hr_target,
        hr_max=args.hr_max,
        cadence_spm=args.cadence,
        weight_kg=args.weight,
        base_altitude_m=args.altitude,
        elevation_amplitude_m=args.elev_amp,
        elevation_cycles=args.elev_cycles,
        gps_jitter_m=args.gps_jitter,
        seed=args.seed,
    )

    if args.route == "track":
        route: RouteSampler = OvalTrackRoute(
            center_lat=args.lat,
            center_lon=args.lon,
            straight_m=args.straight,
            radius_m=args.radius,
            heading_deg=args.heading,
            clockwise=args.clockwise,
            lap_variation_m=args.lap_variation,
            seed=args.seed,
        )
    elif args.route == "waypoints":
        if args.waypoints_file:
            pts = load_waypoints_from_file(args.waypoints_file)
        elif args.waypoints:
            pts = parse_waypoints_inline(args.waypoints)
        else:
            parser.error("waypoints 模式必须提供 --waypoints 或 --waypoints-file")
        route = PolylineRoute(pts, loop=not args.no_loop, out_and_back=args.out_and_back)
    else:
        route = LineRoute(
            start_lat=args.lat,
            start_lon=args.lon,
            bearing_deg=args.heading,
            total_distance_m=args.distance,
            out_and_back=args.out_and_back,
        )

    points = simulate_records(route, cfg)
    fit_bytes = build_fit_bytes(points, cfg)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_bytes(fit_bytes)

    print(f"已生成标准 FIT 2.0 文件: {args.output.resolve()}")
    info = verify_fit_file(args.output)
    print_verify_report(info)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
