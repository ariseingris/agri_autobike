#!/usr/bin/env python3
"""
Agri Autobike ESP32-S3 WebSocket Telemetry Logger & Live CLI Tuner
Connects to SoftAP ws://192.168.4.1:81/ws, streams 20 Hz batches into
logs/run_YYYYMMDD_HHMMSS.csv, sends keepalive pings (for 2.5s failsafe),
and lets you push CLI commands interactively.

Requirements:
    pip install websockets

Usage:
    python3 tools/ws_logger.py
    python3 tools/ws_logger.py --host 192.168.4.1 --port 81
"""

import argparse
import asyncio
import datetime
import json
import os
import sys
import urllib.request

try:
    import websockets
except ImportError:
    print("[ERR] Missing 'websockets' package. Install with: pip install websockets")
    sys.exit(1)

CSV_HEADER = (
    "run_id,seq,t_ms,mode,sp_a,sp_b,rpm_a,rpm_b,"
    "pwm_a,pwm_b,i_a,i_b,cnt_a,cnt_b,cnt_diff,ksync_out\n"
)


def pull_http_file(url: str, out_path: str | None = None) -> None:
    try:
        with urllib.request.urlopen(url, timeout=5) as resp:
            data = resp.read().decode("utf-8", errors="replace")
        if out_path:
            os.makedirs(os.path.dirname(out_path), exist_ok=True)
            with open(out_path, "w", encoding="utf-8") as f:
                f.write(data)
            print(f"[PC OK] Saved {url} -> {out_path} ({len(data)} bytes)")
        else:
            print(data)
    except Exception as exc:
        print(f"[PC ERR] HTTP GET {url} failed: {exc}")


async def run_client(host: str, ws_port: int, http_port: int, out_dir: str) -> None:
    os.makedirs(out_dir, exist_ok=True)
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    csv_path = os.path.join(out_dir, f"run_{ts}.csv")
    ws_url = f"ws://{host}:{ws_port}/ws"

    print(f"[PC] Connecting to {ws_url} ...")
    print(f"[PC] Logging CSV to: {csv_path}")
    print("[PC] Type ESP32 CLI commands (e.g. sp=115, stop, kp=0.7, trim=1.005, save, fs=0)")
    print("[PC] Local helpers: :pull (download /last_run.csv), :cfg (view /config), :quit")

    row_count = 0
    dropped_seq = 0
    last_seq = None

    with open(csv_path, "w", encoding="utf-8", buffering=1) as csv_file:
        csv_file.write(CSV_HEADER)

        async with websockets.connect(ws_url, ping_interval=None) as ws:
            print("[PC] Connected! Type a command and press Enter.")
            stop_event = asyncio.Event()

            async def keepalive_task() -> None:
                while not stop_event.is_set():
                    try:
                        await ws.send("ping")
                    except Exception:
                        break
                    await asyncio.sleep(0.8)

            async def recv_task() -> None:
                nonlocal row_count, dropped_seq, last_seq
                last_status_t = asyncio.get_running_loop().time()
                try:
                    async for raw in ws:
                        try:
                            msg = json.loads(raw)
                        except json.JSONDecodeError:
                            continue
                        mtype = msg.get("t")
                        if mtype == "log":
                            print(f"\r{msg.get('m', '')}")
                        elif mtype == "batch":
                            rows = msg.get("rows", [])
                            for r in rows:
                                csv_file.write(r + "\n")
                                row_count += 1
                                parts = r.split(",")
                                if len(parts) >= 2:
                                    try:
                                        seq = int(parts[1])
                                        if last_seq is not None and seq > last_seq + 1:
                                            dropped_seq += seq - last_seq - 1
                                        last_seq = seq
                                    except ValueError:
                                        pass
                            now_t = asyncio.get_running_loop().time()
                            if rows and (now_t - last_status_t) >= 1.0:
                                last_status_t = now_t
                                p = rows[-1].split(",")
                                if len(p) >= 16:
                                    print(
                                        f"[LIVE rows={row_count} drop={dropped_seq}] "
                                        f"M={p[3]} RPM={p[6]}/{p[7]} PWM={p[8]}/{p[9]} "
                                        f"cntDiff={p[14]} ksync={p[15]}"
                                    )
                except websockets.ConnectionClosed:
                    print("[PC] WebSocket disconnected.")
                finally:
                    stop_event.set()

            async def stdin_task() -> None:
                loop = asyncio.get_running_loop()
                while not stop_event.is_set():
                    line = await loop.run_in_executor(None, sys.stdin.readline)
                    if not line:
                        stop_event.set()
                        break
                    cmd = line.strip()
                    if not cmd:
                        continue
                    if cmd in (":quit", ":q", "exit"):
                        try:
                            await ws.send("stop")
                            await asyncio.sleep(0.1)
                        except Exception:
                            pass
                        stop_event.set()
                        break
                    if cmd == ":pull":
                        pull_ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                        pull_path = os.path.join(out_dir, f"pull_{pull_ts}.csv")
                        await loop.run_in_executor(
                            None, pull_http_file, f"http://{host}:{http_port}/last_run.csv", pull_path
                        )
                        continue
                    if cmd == ":cfg":
                        await loop.run_in_executor(
                            None, pull_http_file, f"http://{host}:{http_port}/config", None
                        )
                        continue
                    await ws.send(cmd)

            tasks = [
                asyncio.create_task(keepalive_task()),
                asyncio.create_task(recv_task()),
                asyncio.create_task(stdin_task()),
            ]
            await stop_event.wait()
            for t in tasks:
                t.cancel()

    print(f"[PC] Closed. Total rows={row_count}, dropped={dropped_seq}, file={csv_path}")


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32-S3 WebSocket CSV Logger & CLI")
    parser.add_argument("--host", default="192.168.4.1", help="ESP32 SoftAP IP")
    parser.add_argument("--port", type=int, default=81, help="WebSocket port")
    parser.add_argument("--http-port", type=int, default=80, help="HTTP port")
    parser.add_argument("--out-dir", default="logs", help="Output directory for CSV logs")
    args = parser.parse_args()

    try:
        asyncio.run(run_client(args.host, args.port, args.http_port, args.out_dir))
    except KeyboardInterrupt:
        print("\n[PC] Interrupted by user.")


if __name__ == "__main__":
    main()
