import datetime as dt
import tempfile
import unittest
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

import fit_generator as fg  # noqa: E402


class TestFitGenerator(unittest.TestCase):
    def test_crc16_self_consistency(self):
        data = b"\x0e\x20\xba\x52\x00\x00\x00\x00.FIT"
        crc = fg.fit_crc16(data)
        self.assertIsInstance(crc, int)
        self.assertGreaterEqual(crc, 0)
        self.assertLessEqual(crc, 0xFFFF)
        # Appending little-endian CRC to payload makes CRC of combined bytes equal 0
        combined = data + crc.to_bytes(2, "little")
        self.assertEqual(fg.fit_crc16(combined), 0)

    def test_track_generation_and_verify(self):
        route = fg.OvalTrackRoute(
            center_lat=39.9042,
            center_lon=116.4074,
            straight_m=84.39,
            radius_m=36.80,
            heading_deg=15.0,
            clockwise=False,
            lap_variation_m=1.5,
            seed=42,
        )
        cfg = fg.ActivityConfig(
            sport="running",
            start_time=dt.datetime(2026, 6, 1, 8, 0, 0, tzinfo=dt.timezone(dt.timedelta(hours=8))),
            distance_m=5000.0,
            avg_speed_mps=1000.0 / 330.0,
            interval_sec=1.0,
            lap_distance_m=1000.0,
            base_altitude_m=30.0,
            elevation_amplitude_m=2.0,
            gps_jitter_m=0.0,
            seed=42,
        )
        points = fg.simulate_records(route, cfg)
        self.assertEqual(len(points), 1651)
        self.assertAlmostEqual(points[-1].distance_m, 5000.0, places=2)

        # Ground-track geodesic length should closely match target distance even with outward lane variation
        geo_len = sum(
            fg.haversine_m(points[i - 1].lat, points[i - 1].lon, points[i].lat, points[i].lon)
            for i in range(1, len(points))
        )
        self.assertLess(abs(geo_len - 5000.0), 10.0)

        # Consecutive laps should exhibit subtle non-zero spatial separation
        p_lap0 = route.sample(40.0)
        p_lap1 = route.sample(route.lap_length_m + 40.0)
        p_lap2 = route.sample(2 * route.lap_length_m + 40.0)
        d01 = fg.haversine_m(*p_lap0, *p_lap1)
        d12 = fg.haversine_m(*p_lap1, *p_lap2)
        self.assertGreater(max(d01, d12), 0.05)
        self.assertLess(max(d01, d12), 5.0)

        # Encode to FIT 2.0 and verify CRC + message counts + lap sums
        raw = fg.build_fit_bytes(points, cfg)
        with tempfile.TemporaryDirectory() as tmpdir:
            out = Path(tmpdir) / "track_5k.fit"
            out.write_bytes(raw)
            info = fg.verify_fit_file(out)

        self.assertEqual(info["protocol_version"], "2.0")
        self.assertTrue(info["header_crc_ok"])
        self.assertTrue(info["file_crc_ok"])
        self.assertEqual(info["records_count"], len(points))
        self.assertEqual(info["laps_count"], 5)
        self.assertEqual(info["message_counts"]["event"], 2)
        self.assertEqual(info["message_counts"]["session"], 1)
        self.assertEqual(info["message_counts"]["activity"], 1)
        self.assertEqual(info["file_id"][1], 255)  # development manufacturer

        lap_dist_sum = sum(l[9] / 100.0 for l in info["laps"])
        self.assertAlmostEqual(lap_dist_sum, 5000.0, places=1)

    def test_waypoints_and_cycling(self):
        pts = fg.load_waypoints_from_file(ROOT / "examples" / "waypoints_sample.json")
        self.assertEqual(len(pts), 4)
        route = fg.PolylineRoute(pts, loop=True)
        cfg = fg.ActivityConfig(
            sport="cycling",
            start_time=dt.datetime(2026, 6, 1, 9, 0, 0, tzinfo=dt.timezone.utc),
            distance_m=6000.0,
            avg_speed_mps=7.5,
            interval_sec=5.0,
            lap_distance_m=3000.0,
            cadence_spm=88,
            seed=7,
        )
        records = fg.simulate_records(route, cfg)
        raw = fg.build_fit_bytes(records, cfg)
        with tempfile.TemporaryDirectory() as tmpdir:
            out = Path(tmpdir) / "cycling.fit"
            out.write_bytes(raw)
            info = fg.verify_fit_file(out)

        self.assertTrue(info["header_crc_ok"])
        self.assertTrue(info["file_crc_ok"])
        self.assertEqual(info["session"][5], 2)  # cycling
        # Cycling cadence stored as full rpm (not divided by 2)
        self.assertGreaterEqual(info["session"][18], 75)
        self.assertLessEqual(info["session"][18], 100)

    def test_line_out_and_back_cli(self):
        with tempfile.TemporaryDirectory() as tmpdir:
            out = Path(tmpdir) / "line.fit"
            rc = fg.main([
                "-o", str(out),
                "--route", "line",
                "--out-and-back",
                "--heading", "90",
                "--distance", "2000",
                "--pace", "5:00",
                "--lap-distance", "1000",
            ])
            self.assertEqual(rc, 0)
            self.assertTrue(out.exists())
            rc_v = fg.main(["--verify", str(out)])
            self.assertEqual(rc_v, 0)


if __name__ == "__main__":
    unittest.main()
