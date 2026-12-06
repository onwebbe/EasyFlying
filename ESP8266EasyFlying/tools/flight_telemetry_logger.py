#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
ESP8266 EasyFlying 飞行姿态与遥测记录工具 (Ground Station Telemetry Logger)
--------------------------------------------------------------------------
功能:
  1. 监听 UDP 8266 端口，实时接收飞控广播的 'fc_telem' 遥测数据包;
  2. 终端单行动态刷新姿态仪表 (Roll, Pitch, Yaw, Alt, Vario, Mode, RSSI);
  3. 实时追加写入带时间戳的 CSV 文件 (例如 flight_log_20261201_143000.csv);
  4. 支持 Ctrl+C 优雅退出，并可选直接调用 matplotlib 绘制姿态曲线 (--plot 参数)。

使用步骤:
  1. 电脑 WiFi 加入遥控器 AP (RemoteController-xxxx, 默认密码 12345678);
  2. 运行脚本:
       python3 tools/flight_telemetry_logger.py
     若安装了 matplotlib 且想在退出后立即看图:
       python3 tools/flight_telemetry_logger.py --plot
"""

import socket
import json
import csv
import time
import os
import sys
import argparse
from datetime import datetime

DEFAULT_PORT = 8266

MODE_MAP = {
    0: "DISARMED",
    1: "ARMING",
    2: "ARMED",
    3: "FAILSAFE"
}

def main():
    parser = argparse.ArgumentParser(description="ESP8266 EasyFlying Telemetry Logger")
    parser.add_argument("-p", "--port", type=int, default=DEFAULT_PORT, help=f"UDP 监听端口 (默认 {DEFAULT_PORT})")
    parser.add_argument("-o", "--output", type=str, default="", help="自定义保存的 CSV 文件路径")
    parser.add_argument("--plot", action="store_true", help="退出记录后自动调用 matplotlib 绘制 Roll/Pitch 曲线")
    args = parser.parse_args()

    # 1. 建立 UDP Socket
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    # 允许地址与端口复用
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except Exception:
            pass

    try:
        sock.bind(("0.0.0.0", args.port))
    except Exception as e:
        print(f"[错误] 绑定 UDP 端口 {args.port} 失败: {e}")
        print("请检查端口是否被占用，或者是否有网络权限。")
        return

    # 2. 准备输出文件
    if args.output:
        csv_filename = args.output
    else:
        start_time_str = datetime.now().strftime("%Y%m%d_%H%M%S")
        csv_filename = f"flight_log_{start_time_str}.csv"

    # 如果有上级目录自动创建
    out_dir = os.path.dirname(csv_filename)
    if out_dir and not os.path.exists(out_dir):
        os.makedirs(out_dir, exist_ok=True)

    fields = [
        "time_s", "mode_id", "mode_name", "throttle_pct",
        "roll_deg", "pitch_deg", "yaw_deg",
        "altitude_cm", "vario_cm_s",
        "linked", "arm_block", "rssi_dbm"
    ]

    print("=" * 70)
    print("   ✈️  ESP8266 EasyFlying 飞行姿态地面站记录工具")
    print(f"   📡 监听端口: {args.port} (UDP 广播)")
    print(f"   💾 保存路径: {csv_filename}")
    print("   📶 请确保电脑已连接到遥控器 WiFi 热点 (RemoteController-xxxx)")
    print("   🛑 随时按 Ctrl + C 停止记录并生成汇总")
    print("=" * 70)

    packet_count = 0
    start_epoch = None

    with open(csv_filename, mode='w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(fields)
        f.flush()

        try:
            while True:
                data, addr = sock.recvfrom(1024)
                if start_epoch is None:
                    start_epoch = time.time()
                now_rel = time.time() - start_epoch

                try:
                    payload = json.loads(data.decode('utf-8', errors='ignore'))
                except json.JSONDecodeError:
                    continue

                if payload.get("type") != "fc_telem":
                    continue

                d = payload.get("data", {})
                mode_id = d.get("m", 0)
                mode_name = MODE_MAP.get(mode_id, f"UNKNOWN({mode_id})")
                thr_raw = d.get("th", 0)
                thr_pct = thr_raw / 10.0  # 0..1000 -> 0.0..100.0%
                roll = float(d.get("r", 0.0))
                pitch = float(d.get("p", 0.0))
                yaw = float(d.get("y", 0.0))
                alt = int(d.get("a", 0))
                vario = int(d.get("v", 0))
                linked = int(d.get("l", 0))
                arm_block = int(d.get("b", 0))
                rssi = int(d.get("rs", 0))

                # 写入 CSV 并刷新
                writer.writerow([
                    f"{now_rel:.3f}", mode_id, mode_name, f"{thr_pct:.1f}",
                    f"{roll:.2f}", f"{pitch:.2f}", f"{yaw:.2f}",
                    alt, vario, linked, arm_block, rssi
                ])
                f.flush()

                packet_count += 1

                # 控制台动态单行刷新
                status_color = "\033[92m" if mode_id == 2 else "\033[93m"  # ARMED 绿色, 其它黄色
                reset_color = "\033[0m"

                sys.stdout.write(
                    f"\r[{now_rel:6.1f}s] 包数:{packet_count:5d} | "
                    f"状态:{status_color}{mode_name:<8}{reset_color} | "
                    f"Thr:{thr_pct:5.1f}% | "
                    f"Roll:{roll:5.1f}° | Pitch:{pitch:5.1f}° | Yaw:{yaw:5.1f}° | "
                    f"Alt:{alt:4d}cm | RSSI:{rssi:3d}dBm"
                )
                sys.stdout.flush()

        except KeyboardInterrupt:
            total_dur = (time.time() - start_epoch) if start_epoch else 0.0
            avg_rate = (packet_count / total_dur) if total_dur > 0 else 0.0
            print("\n" + "=" * 70)
            print("   ✅ 记录已停止！")
            print(f"   ⏱️  总时长: {total_dur:.1f} 秒 | 接收数据包: {packet_count} 帧 | 平均频率: {avg_rate:.1f} Hz")
            print(f"   📁 文件已保存至: {os.path.abspath(csv_filename)}")
            print("=" * 70)
        finally:
            sock.close()

    # 可选绘图
    if args.plot and packet_count > 0:
        try:
            import pandas as pd
            import matplotlib.pyplot as plt

            df = pd.read_csv(csv_filename)
            plt.figure(figsize=(10, 6))
            plt.subplot(2, 1, 1)
            plt.plot(df["time_s"], df["roll_deg"], label="Roll (°)", color="blue")
            plt.plot(df["time_s"], df["pitch_deg"], label="Pitch (°)", color="red")
            plt.title("Flight Attitude (Roll / Pitch)")
            plt.xlabel("Time (s)")
            plt.ylabel("Angle (deg)")
            plt.grid(True)
            plt.legend()

            plt.subplot(2, 1, 2)
            plt.plot(df["time_s"], df["yaw_deg"], label="Yaw (°)", color="green")
            plt.plot(df["time_s"], df["altitude_cm"], label="Altitude (cm)", color="purple")
            plt.title("Yaw & Altitude")
            plt.xlabel("Time (s)")
            plt.grid(True)
            plt.legend()

            plt.tight_layout()
            plt.show()
        except ImportError:
            print("[提示] 未安装 pandas 或 matplotlib，跳过画图。可通过 pip install pandas matplotlib 安装。")

if __name__ == "__main__":
    main()
