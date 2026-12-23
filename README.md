# 🗺️ FIT Map Studio

[![CI](https://github.com/neuronanoda/fit-map-studio/actions/workflows/ci.yml/badge.svg)](https://github.com/neuronanoda/fit-map-studio/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
[![Zero Dependencies](https://img.shields.io/badge/dependencies-zero-brightgreen.svg)](#)

**零第三方依赖**的标准 **Garmin / ANT+ FIT 2.0** 运动测试数据生成与可视化地图编辑工具 —— 同时提供**纯前端单文件地图工作台**（`index.html`）与 **Python 命令行工具**（`fit_generator.py`）。

**Zero-dependency** Garmin/ANT+ **FIT 2.0** synthetic activity generator, verifier, and interactive map studio — combining a single-file browser map editor (`index.html`) with a pure-stdlib Python CLI (`fit_generator.py`).

👉 **在线体验 / Live Demo (GitHub Pages)**: https://neuronanoda.github.io/fit-map-studio/

---

## ✨ 核心特性 / Features

- **严格遵循 FIT 2.0 二进制协议**：
  - 完整生成 14 字节 Header（`Protocol 2.0` + `Header CRC-16`）与尾部 `File CRC-16`；
  - 写入完整标准消息流：`file_id` → `file_creator` → `device_info` → `event(start)` → `record(×N)` → `event(stop_all)` → `lap(×M)` → `session` → `activity`；
  - 包含 GPS 经纬度、时间戳、累计距离、标准/增强速度、标准/增强海拔、心率、步频/踏频、累计爬升/下降、分段 Lap 与包围盒（`nec`/`swc`）。
- **可视化交互地图工作台（[index.html](index.html)）**：
  - **🏟️ 操场跑道模式**：点击地图放置标准 400m 椭圆跑道，拖动**蓝点**平移、拖动**橙点（↻）**旋转贴合卫星图，支持**每圈细微道次偏移 + 慢速二维漂移 + 每圈节奏微差**（$C^1$ 连续且自动做地面弧长归一化）；
  - **📍 自由描点模式**：地图左键打点、拖动绿点微调、右键删除，支持闭环循环或折返；
  - **📏 直线/折返模式**：按方位角生成直线或中点折返路线；
  - **多底图 + 自动坐标系无损纠偏**：支持高德卫星图/矢量图（自动完成 **WGS-84 ↔ GCJ-02** 往返对齐，误差 `< 0.01 m`）、Esri 卫星图与 OpenStreetMap，导出始终保持标准 **WGS-84**；
  - **实时联动回放与导入**：底部同步展示速度 / 心率 / 海拔曲线与 Lap 分段表，悬停曲线联动定位地图；支持直接拖入已有 `.fit` / `.gpx` / `.json` / `.csv` 文件预览与再编辑；
  - **一键联动 Python**：支持浏览器本地直接下载 `.fit` / `.gpx` / 路径 `.json`，或一键复制等效 `fit_generator.py` 命令行参数。
- **零依赖 Python 命令行与内置校验器（[fit_generator.py](fit_generator.py)）**：
  - 仅使用 Python 3.8+ 标准库，方便自动化测试、批量生成数据或直接 `import` 二次开发；
  - 内置 `--verify` 子命令，可解码任意 `.fit` 文件并校检 Header/File CRC-16 与汇总明细。

---

## 🚀 快速开始 / Quick Start

### 1. 网页可视化使用（推荐）
- 直接访问在线版：https://neuronanoda.github.io/fit-map-studio/
- 或克隆/下载仓库后，直接用 Chrome / Edge 双击打开根目录的 `index.html`。

### 2. Python 命令行使用

```bash
# 1. 生成 5 公里标准操场跑（带每圈 1.5m 细微道次差异、每 1km 自动分 Lap）
python fit_generator.py \
  -o sample_track_5k.fit \
  --route track --lat 39.9042 --lon 116.4074 --heading 15 \
  --distance 5000 --pace 5:30 --lap-distance 1000 --lap-variation 1.5 \
  --hr-start 88 --hr-target 152 --cadence 170 \
  --altitude 30 --elev-amp 1.5 \
  --start-time 2026-06-01T08:00:00

# 2. 从路径点 JSON/CSV 文件生成闭环路线
python fit_generator.py \
  -o sample_loop.fit \
  --route waypoints --waypoints-file examples/waypoints_sample.json \
  --distance 4000 --pace 6:00 --lap-distance 1000 --elev-amp 6 --interval 2

# 3. 骑行折返路线（步频自动按完整 rpm 写入）
python fit_generator.py \
  -o sample_cycling.fit \
  --sport cycling --route line --out-and-back --heading 45 \
  --distance 10000 --speed 7.5 --cadence 88 --lap-distance 5000 --interval 5

# 4. 校验任意 .fit 文件的 CRC-16 与消息结构
python fit_generator.py --verify sample_track_5k.fit
```

查看全部参数说明：
```bash
python fit_generator.py --help
```

---

## 📁 目录结构 / Project Structure

```text
fit-map-studio/
├── index.html                  # 单文件可视化地图工作台（GitHub Pages 入口）
├── fit_generator.py            # 零依赖 Python FIT 2.0 编码与校验工具
├── examples/
│   └── waypoints_sample.json   # 示例 WGS-84 路径点配置
├── tests/
│   └── test_fit_generator.py   # 零依赖 unittest 单元测试
├── .github/workflows/ci.yml    # GitHub Actions 自动化交叉校验（Python + Node.js）
├── LICENSE                     # MIT License
└── README.md
```

---

## 🧪 运行测试 / Running Tests

```bash
python -m unittest discover -s tests -v
```

---

## ⚠️ 声明 / Disclaimer

本项目按 Garmin FIT 官方规范将生成文件的 `manufacturer` 标记为 `255 (development)`，仅用于 **FIT 二进制协议学习、运动软件解析测试、GPS 可视化演示与开发调试**。请遵守各运动平台的使用条款，勿用于任何违规或作弊用途。

This tool tags generated files with `manufacturer = 255 (development)` per the official Garmin FIT specification and is intended strictly for **protocol study, fitness app testing, data visualization, and software development**.

## 📄 License

[MIT License](LICENSE)
