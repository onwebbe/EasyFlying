#!/usr/bin/env python3
"""Collect EasyFlying telemetry (8266) and diagnostics (8268) into one CSV.

Usage: python3 tools/flight_telemetry_logger.py [--plot]
The computer must join the remote controller's WiFi AP. Old firmware is
supported: unavailable diagnostics stay blank, never silently become zero.
An adjacent .jsonl file preserves received packets, including late/duplicates.
Diagnostics are buffered on the FC during flight. Disarm, wait 5 seconds for
download, then Ctrl+C: the CSV is rebuilt with late diagnostic rows merged in.
"""

import argparse
import csv
import json
import math
import selectors
import socket
import struct
import sys
import time
from collections import OrderedDict
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import Any

DEFAULT_PORT = 8266
DEFAULT_DIAG_PORT = 8268
RECORD_STRUCT = struct.Struct("<14Ii33f9h4H3Bb4B10B16s")
MODE_MAP = {0: "DISARMED", 1: "ARMING", 2: "ARMED", 3: "FAILSAFE"}
BASE_FIELDS = [
    "time_s", "mode_id", "mode_name", "throttle_pct", "roll_deg",
    "pitch_deg", "yaw_deg", "altitude_cm", "vario_cm_s", "linked",
    "arm_block", "rssi_dbm",
]
SCALAR_FIELDS = {
    "ms": "fc_time_ms", "seq": "sequence", "fw": "firmware",
    "frame": "frame", "rx_age": "rx_age_ms", "mh": "mag_enabled",
    "iu": "imu_sample_us", "au": "attitude_sample_us",
    "mu": "mag_sample_us", "dt": "loop_interval_us",
    "peak": "loop_peak_us", "late": "loop_late_count",
    "tx": "previous_telem_tx_us", "run": "pwm_running",
    "dx": "previous_diag_tx_us", "drop": "diag_overwritten",
    "cp": "diag_capture_us", "dc": "diag_scheduled",
}

# Wire integer scale and offset: decoded = (wire - offset) / scale.
VECTOR_FIELDS = {
    "rx": ([f"rx_{axis}" for axis in ("roll", "pitch", "yaw")], 1, 0),
    "gyro": ([f"gyro_{axis}_dps" for axis in "xyz"], 10, 0),
    "acc": ([f"accel_{axis}_g" for axis in "xyz"], 1000, 0),
    "mag": ([f"mag_{axis}_raw" for axis in "xyz"], 1, 0),
    "sa": (["setpoint_roll_deg", "setpoint_pitch_deg"], 10, 0),
    "sr": ([f"setpoint_{a}_dps" for a in ("roll", "pitch", "yaw")], 10, 0),
    "po": ([f"pid_out_{a}" for a in ("roll", "pitch", "yaw")], 10000, 0),
    "pp": ([f"pid_p_{a}" for a in ("roll", "pitch", "yaw")], 10000, 0),
    "pi": ([f"pid_i_{a}" for a in ("roll", "pitch", "yaw")], 10000, 0),
    "pd": ([f"pid_d_{a}" for a in ("roll", "pitch", "yaw")], 10000, 0),
    "motor": ([f"motor_{i}_mix" for i in range(1, 5)], 1000, 1000),
    "duty": ([f"motor_{i}_duty_1023" for i in range(1, 5)], 1, 0),
    "off": (["offset_roll_deg", "offset_pitch_deg"], 100, 0),
    "cfg": (["pid_angle_p_disp"] + [
        f"pid_{axis}_{term}_disp"
        for axis in ("roll", "pitch", "yaw") for term in ("p", "i", "d")
    ], 1, 0),
    "lim": (["rate_i_limit", "rate_out_limit"], 10000, 0),
}
FIELDS = BASE_FIELDS + ["source_ip", "diag_present"]
FIELDS += list(SCALAR_FIELDS.values())
FIELDS += [name for names, _, _ in VECTOR_FIELDS.values() for name in names]
NATIVE_VECTORS = {"gyro", "acc", "mag", "sa", "sr", "po", "pp", "pi",
                  "pd", "off", "lim"}


def decode_record(raw: bytes) -> dict:
    """Decode the fixed 252-byte little-endian FC record (schema EFD2)."""
    if len(raw) != RECORD_STRUCT.size or raw[:4] != b"EFD2":
        raise ValueError("invalid diagnostic record size/magic")
    values = iter(RECORD_STRUCT.unpack(raw))
    headers = ("magic", "ms", "seq", "iu", "au", "mu", "dt", "peak",
               "late", "tx", "dx", "drop", "rx_age", "cp", "a")
    data = dict(zip(headers, (next(values) for _ in headers)))
    for key, size in (("att", 3), ("gyro", 3), ("acc", 3), ("mag", 3),
                      ("sa", 2), ("sr", 3), ("po", 3), ("pp", 3),
                      ("pi", 3), ("pd", 3), ("off", 2), ("lim", 2)):
        vector = [next(values) for _ in range(size)]
        data[key] = [v if math.isfinite(v) else None for v in vector]
    data["r"], data["p"], data["y"] = data.pop("att")
    data["v"], data["th"] = next(values), next(values)
    for key, size in (("rx", 3), ("motor", 4), ("duty", 4)):
        data[key] = [next(values) for _ in range(size)]
    for key in ("m", "l", "b", "rs", "mh", "run", "frame", "reserved"):
        data[key] = next(values)
    data["cfg"] = [next(values) for _ in range(10)]
    data["fw"] = next(values).split(b"\0", 1)[0].decode("ascii")
    data["frame"] = {0: "quad", 1: "plane"}.get(data["frame"], "unknown")
    data.update(dv=2, dc=1)
    return {"type": "fc_diag", "data": data}


def scaled(value: Any, scale: float = 1, offset: float = 0) -> Any:
    """Decode a finite numeric field; missing/invalid values remain blank."""
    if not isinstance(value, (int, float)) or isinstance(value, bool):
        return ""
    if not math.isfinite(value):
        return ""
    return (value - offset) / scale


def make_row(data: dict, source: str, received: float) -> dict:
    """Flatten schema v1 without conflating missing values and real zeros."""
    row = dict.fromkeys(FIELDS, "")
    mode = data.get("m", "")
    if not isinstance(mode, int):
        mode = ""
    row.update(time_s=f"{received:.3f}", mode_id=mode, source_ip=source,
               mode_name=MODE_MAP.get(mode, f"UNKNOWN({mode})"),
               throttle_pct=scaled(data.get("th"), 10),
               diag_present=int(data.get("dv") in (1, 2)))
    for key, column in {
        "r": "roll_deg", "p": "pitch_deg", "y": "yaw_deg",
        "a": "altitude_cm", "v": "vario_cm_s", "l": "linked",
        "b": "arm_block", "rs": "rssi_dbm",
    }.items():
        row[column] = scaled(data.get(key))
    for key, column in SCALAR_FIELDS.items():
        value = data.get(key)
        row[column] = value if isinstance(value, str) else scaled(value)
    for key, (columns, scale, offset) in VECTOR_FIELDS.items():
        if data.get("dv") == 2 and key in NATIVE_VECTORS:
            scale = 1
        values = data.get(key)
        if not isinstance(values, list) or len(values) != len(columns):
            continue
        for column, value in zip(columns, values):
            row[column] = scaled(value, scale, offset)
    return row


@dataclass
class PendingFrame:
    data: dict
    source: str
    received: float
    deadline: float
    diagnostic: bool


class FrameCollector:
    """Prefer self-contained diagnostics; fall back after bounded UDP delay.

    Pair by (source IP, sequence, FC timestamp), not computer receive time.
    Keep recent completed keys to suppress duplicates and late base packets.
    Late diagnostic packets are still available in the raw JSONL capture.
    """

    def __init__(self, wait_s: float = 0.5, max_pending: int = 64) -> None:
        self.wait_s = wait_s
        self.max_pending = max_pending
        self.pending: OrderedDict[tuple, PendingFrame] = OrderedDict()
        self.completed: OrderedDict[tuple, None] = OrderedDict()

    def accept(self, payload: dict, source: str, now: float) -> list[dict]:
        kind, data = payload.get("type"), payload.get("data")
        if kind not in ("fc_telem", "fc_diag") or not isinstance(data, dict):
            return []
        diagnostic = kind == "fc_diag"
        if diagnostic and data.get("dv") not in (1, 2):
            return []
        seq, stamp = data.get("seq"), data.get("ms")
        if not isinstance(seq, int) or not isinstance(stamp, int):
            return [] if diagnostic else [make_row(data, source, now)]
        key = (source, seq, stamp)
        if key in self.completed:
            return self.flush(now)
        if key not in self.pending:
            self.pending[key] = PendingFrame(
                data.copy(), source, now, now + self.wait_s, diagnostic,
            )
        elif diagnostic:
            self.pending[key].data = data.copy()
            self.pending[key].diagnostic = True
        return self.flush(now)

    def flush(self, now: float, force: bool = False) -> list[dict]:
        rows = []
        while self.pending:
            key = next(iter(self.pending))
            frame = self.pending[key]
            ready = force or frame.diagnostic or now >= frame.deadline
            if not ready and len(self.pending) <= self.max_pending:
                break
            self.pending.pop(key)
            rows.append(make_row(frame.data, frame.source, frame.received))
            self.completed[key] = None
            if len(self.completed) > 256:
                self.completed.popitem(last=False)
        return rows


def open_receiver(port: int) -> socket.socket:
    """Create a nonblocking UDP listener, closing it if bind fails."""
    receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        receiver.bind(("0.0.0.0", port))
        receiver.setblocking(False)
    except OSError:
        receiver.close()
        raise
    return receiver


def write_rows(writer: Any, stream: Any, rows: list[dict]) -> tuple[int, int]:
    """Write paired rows and display whether diagnostics are present."""
    if not rows:
        return 0, 0
    writer.writerows(rows)
    stream.flush()
    row = rows[-1]
    print(f"\r[{row['time_s']}s] {row['mode_name']} "
          f"Thr={row['throttle_pct']}% R={row['roll_deg']} "
          f"P={row['pitch_deg']} Y={row['yaw_deg']} "
          f"DIAG={'OK' if row['diag_present'] else 'BUFFERED/WAIT'}        ",
          end="", flush=True)
    return len(rows), sum(row["diag_present"] for row in rows)


def receive_packet(receiver: socket.socket) -> tuple[dict, str] | None:
    """Ignore unrelated status/ack packets and malformed datagrams."""
    try:
        raw, address = receiver.recvfrom(4096)
    except BlockingIOError:
        return None
    try:
        payload = (decode_record(raw) if raw[:4] == b"EFD2"
                   else json.loads(raw.decode("utf-8")))
    except (UnicodeDecodeError, ValueError, struct.error):
        return None
    if not isinstance(payload, dict):
        return None
    if payload.get("type") not in ("fc_telem", "fc_diag"):
        return None
    return payload, address[0]


def finalize_csv(raw_path: Path, csv_path: Path) -> tuple[int, int, int]:
    """Merge delayed downloads, retaining the original receive time per row.

    The raw JSONL is durable throughout recording. Rebuild from it on Ctrl+C
    so a diagnostic arriving seconds after its base packet is never discarded.
    Preserve first-seen order; use fc_time_ms for flight timing/plots.
    """
    records = OrderedDict()
    with raw_path.open(encoding="utf-8") as stream:
        for index, line in enumerate(stream):
            item = json.loads(line)
            packet, source = item["packet"], item["source_ip"]
            data = packet.get("data")
            if not isinstance(data, dict):
                continue
            diagnostic = packet["type"] == "fc_diag"
            if diagnostic and data.get("dv") not in (1, 2):
                continue
            key = (source, data.get("seq"), data.get("ms"))
            if not all(isinstance(value, int) for value in key[1:]):
                key = (source, "legacy", index)
            if key not in records:
                records[key] = PendingFrame(
                    data, source, item["time_s"], 0, diagnostic,
                )
            elif diagnostic:
                records[key].data = data
                records[key].diagnostic = True
    rows = [make_row(r.data, r.source, r.received) for r in records.values()]
    with csv_path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    return (len(rows), sum(row["diag_present"] for row in rows),
            sum(row["diag_scheduled"] == 1 for row in rows))


def capture(selector: Any, csv_stream: Any, raw_stream: Any) -> tuple[int, int]:
    """Capture until Ctrl+C, flushing pending base packets on shutdown."""
    writer = csv.DictWriter(csv_stream, fieldnames=FIELDS)
    writer.writeheader()
    csv_stream.flush()
    collector = FrameCollector()
    start = None
    count = diagnostics = 0
    try:
        while True:
            for key, _ in selector.select(timeout=0.1):
                packet = receive_packet(key.fileobj)
                if packet is None:
                    continue
                payload, source = packet
                if start is None:
                    start = time.monotonic()
                now = time.monotonic() - start
                raw_stream.write(json.dumps({
                    "time_s": now, "source_ip": source, "packet": payload,
                }, ensure_ascii=False) + "\n")
                raw_stream.flush()
                rows = collector.accept(payload, source, now)
                added, detailed = write_rows(writer, csv_stream, rows)
                count += added
                diagnostics += detailed
            now = time.monotonic() - start if start is not None else 0
            added, detailed = write_rows(
                writer, csv_stream, collector.flush(now),
            )
            count += added
            diagnostics += detailed
    except KeyboardInterrupt:
        added, detailed = write_rows(
            writer, csv_stream, collector.flush(0, force=True),
        )
        return count + added, diagnostics + detailed


def plot_csv(path: Path) -> None:
    """Plot attitude using FC time when available, receive time otherwise."""
    try:
        import matplotlib.pyplot as plt
        import pandas as pd
    except ImportError:
        print("绘图需要 pandas 和 matplotlib。")
        return
    frame = pd.read_csv(path)
    if frame.empty:
        return
    x = frame["time_s"]
    if frame["fc_time_ms"].notna().all():
        x = (frame["fc_time_ms"] - frame["fc_time_ms"].iloc[0]) / 1000
    _, axes = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for name in ("roll_deg", "pitch_deg", "yaw_deg"):
        axes[0].plot(x, frame[name], label=name)
    axes[1].plot(x, frame["throttle_pct"], label="throttle_pct")
    for axis in axes:
        axis.grid(True)
        axis.legend()
    axes[1].set_xlabel("Time (s)")
    plt.tight_layout()
    plt.show()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("-p", "--port", type=int, default=DEFAULT_PORT)
    parser.add_argument("--diag-port", type=int, default=DEFAULT_DIAG_PORT)
    parser.add_argument("-o", "--output", default="")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args()
    if args.port == args.diag_port:
        parser.error("基础遥测与诊断端口必须不同")
    if not all(1 <= port <= 65535 for port in (args.port, args.diag_port)):
        parser.error("UDP 端口必须在 1..65535 内")
    name = args.output or datetime.now().strftime("flight_log_%Y%m%d_%H%M%S.csv")
    path = Path(name)
    raw_path = path.with_name(path.stem + "_raw.jsonl")
    if path.resolve() == raw_path.resolve():
        parser.error("输出文件名与原始数据文件名冲突")
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with ExitStack() as stack:
            selector = stack.enter_context(selectors.DefaultSelector())
            for port in (args.port, args.diag_port):
                receiver = stack.enter_context(open_receiver(port))
                selector.register(receiver, selectors.EVENT_READ)
            stream = stack.enter_context(path.open("w", newline="", encoding="utf-8"))
            raw_stream = stack.enter_context(raw_path.open("w", encoding="utf-8"))
            print(f"监听 UDP {args.port}/{args.diag_port}；Ctrl+C 停止")
            print(f"CSV: {path.resolve()}\n原始包: {raw_path.resolve()}")
            print("结束测试后先解除武装，等待约 5 秒回传，再 Ctrl+C 合并 CSV。")
            capture(selector, stream, raw_stream)
        count, diagnostics, scheduled = finalize_csv(raw_path, path)
    except OSError as error:
        print(f"\n记录失败: {error}", file=sys.stderr)
        return 1
    print(f"\n已保存 {count} 帧；诊断 {diagnostics}/{scheduled} 帧。")
    if count and not diagnostics:
        print("未收到诊断包：请确认飞控已解除武装、运行 0.3.2-diag，"
              "并允许 UDP 8268。")
    if args.plot:
        plot_csv(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
