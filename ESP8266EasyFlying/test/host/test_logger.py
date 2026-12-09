"""Round-trip actual C++ telemetry and exercise UDP pairing/loss paths."""

import csv
import io
import json
import os
import selectors
import socket
import sys
import tempfile
import unittest
from contextlib import ExitStack, redirect_stdout
from copy import deepcopy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools"))
import flight_telemetry_logger as logger  # noqa: E402


class LoggerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        path = Path(os.environ["FC_FRAME_FIXTURE"])
        cls.lines = path.read_text().splitlines()
        cls.frames = [logger.decode_record(bytes.fromhex(line[5:]))
                      if line.startswith("EFD2:") else json.loads(line)
                      for line in cls.lines]

    def setUp(self) -> None:
        self.base, self.diag = deepcopy(self.frames[:2])
        self.collector = logger.FrameCollector()
        self.source = "192.168.4.2"

    def test_firmware_to_csv_preserves_units_and_zero(self) -> None:
        row = logger.make_row(self.diag["data"], self.source, 0)
        self.assertAlmostEqual(row["gyro_z_dps"], 42.3, places=4)
        self.assertEqual(row["gyro_x_dps"], 0)
        self.assertAlmostEqual(row["accel_y_g"], -0.12)
        self.assertEqual(row["mag_z_raw"], -890)
        self.assertAlmostEqual(row["pid_i_yaw"], -0.12)
        self.assertAlmostEqual(row["pid_out_yaw"], -0.35)
        self.assertEqual(row["motor_1_mix"], 0)
        self.assertEqual(row["motor_2_mix"], 0.5)
        self.assertEqual(row["motor_1_duty_1023"], 205)
        self.assertEqual(row["throttle_pct"], 51.5)
        self.assertAlmostEqual(row["offset_pitch_deg"], -1.23)
        self.assertEqual(row["rx_age_ms"], 20)
        self.assertEqual(row["pid_angle_p_disp"], 18)

    def test_base_then_diag_produces_one_full_row(self) -> None:
        self.assertEqual(self.collector.accept(self.base, self.source, 0), [])
        rows = self.collector.accept(self.diag, self.source, 0.1)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["diag_present"], 1)
        self.assertEqual(rows[0]["time_s"], "0.000")
        self.assertEqual(self.collector.accept(self.base, self.source, 0.2), [])

    def test_diag_can_arrive_first_or_without_base(self) -> None:
        rows = self.collector.accept(self.diag, self.source, 0)
        self.assertEqual(len(rows), 1)
        self.assertEqual(self.collector.accept(self.base, self.source, 0.1), [])
        self.assertEqual(self.collector.accept(self.diag, self.source, 0.2), [])

    def test_lost_diag_leaves_blank_columns(self) -> None:
        self.collector.accept(self.base, self.source, 0)
        self.assertEqual(self.collector.flush(0.49), [])
        rows = self.collector.flush(0.51)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["diag_present"], 0)
        self.assertEqual(rows[0]["gyro_x_dps"], "")
        self.assertEqual(rows[0]["motor_1_mix"], "")
        self.assertEqual(self.collector.accept(self.diag, self.source, 0.8), [])

    def test_source_and_fc_time_prevent_wrong_pairing(self) -> None:
        self.collector.accept(self.base, self.source, 0)
        self.collector.accept(self.diag, "192.168.4.3", 0.1)
        rows = self.collector.flush(1)
        self.assertEqual([r["diag_present"] for r in rows], [0, 1])
        reboot = deepcopy(self.diag)
        reboot["data"]["ms"] = 1
        rows = self.collector.accept(reboot, "192.168.4.3", 1.1)
        self.assertEqual(len(rows), 1)

    def test_legacy_firmware_and_unknown_schema(self) -> None:
        legacy = deepcopy(self.base)
        del legacy["data"]["seq"]
        del legacy["data"]["ms"]
        rows = self.collector.accept(legacy, self.source, 0)
        self.assertEqual(rows[0]["fc_time_ms"], "")
        self.diag["data"]["dv"] = 99
        self.assertEqual(self.collector.accept(self.diag, self.source, 0), [])

    def test_pending_queue_is_bounded_and_shutdown_flushes(self) -> None:
        collector = logger.FrameCollector(max_pending=2)
        rows = []
        for seq in range(4):
            packet = deepcopy(self.base)
            packet["data"]["seq"] = seq
            rows += collector.accept(packet, self.source, 0)
        self.assertEqual(len(collector.pending), 2)
        rows += collector.flush(0, force=True)
        self.assertEqual([r["sequence"] for r in rows], [0, 1, 2, 3])

    def test_invalid_values_are_blank_and_packets_fit(self) -> None:
        row = logger.make_row(self.frames[4]["data"], self.source, 0)
        self.assertEqual(row["gyro_x_dps"], "")
        self.assertEqual(row["roll_deg"], "")
        for line in self.lines:
            if line.startswith("EFD2:"):
                self.assertEqual(len(bytes.fromhex(line[5:])), 252)
            else:
                self.assertLess(len(line), 240)

    def test_two_udp_ports_capture_csv_and_raw_without_duplicates(self) -> None:
        with ExitStack() as stack:
            selector = stack.enter_context(selectors.DefaultSelector())
            sender = stack.enter_context(socket.socket(socket.AF_INET, socket.SOCK_DGRAM))
            for raw in (self.lines[0].encode(), bytes.fromhex(self.lines[1][5:])):
                receiver = stack.enter_context(logger.open_receiver(0))
                selector.register(receiver, selectors.EVENT_READ)
                target = ("127.0.0.1", receiver.getsockname()[1])
                sender.sendto(raw, target)
            csv_stream, raw_stream = io.StringIO(), io.StringIO()
            class TwoPackets:
                calls = 0
                delivered = 0

                def select(self, timeout: float) -> list:
                    self.calls += 1
                    if self.delivered >= 2 or self.calls > 3:
                        raise KeyboardInterrupt
                    ready = selector.select(timeout=1)
                    self.delivered += len(ready)
                    return ready

            with redirect_stdout(io.StringIO()):
                count, diagnostics = logger.capture(TwoPackets(), csv_stream, raw_stream)
        self.assertEqual((count, diagnostics), (1, 1))
        self.assertEqual(len(list(csv.DictReader(io.StringIO(csv_stream.getvalue())))), 1)
        self.assertEqual(len(raw_stream.getvalue().splitlines()), 2)

    def test_delayed_flight_download_upgrades_csv_without_duplicates(self) -> None:
        raw_items = [
            {"time_s": 0, "source_ip": self.source, "packet": self.base},
            {"time_s": 15, "source_ip": self.source, "packet": self.diag},
            {"time_s": 16, "source_ip": self.source, "packet": self.diag},
        ]
        with tempfile.TemporaryDirectory() as directory:
            raw_path, csv_path = Path(directory) / "raw.jsonl", Path(directory) / "out.csv"
            raw_path.write_text("\n".join(json.dumps(item) for item in raw_items))
            self.assertEqual(logger.finalize_csv(raw_path, csv_path), (1, 1, 1))
            with csv_path.open() as stream:
                rows = list(csv.DictReader(stream))
        self.assertEqual(rows[0]["time_s"], "0.000")
        self.assertEqual(rows[0]["diag_present"], "1")
        self.assertAlmostEqual(float(rows[0]["gyro_z_dps"]), 42.3, places=4)


if __name__ == "__main__":
    unittest.main()
