#!/usr/bin/env python3
"""
Serial-to-UDP Bridge for VS Code Teleplot (127.0.0.1:47269) + Interactive CLI.

Solves the Linux /dev/ttyACM0 port conflict and DTR/RTS auto-reset issue:
1. Opens /dev/ttyACM0 with DTR=False, RTS=False so ESP32-S3 NEVER resets on connect.
2. Forwards all '>var:value' telemetry lines via UDP to 127.0.0.1:47269
   (VS Code Teleplot plots UDP localhost:47269 automatically without Serial Connect!).
3. Prints all '# ...' logs (M1, M2, M3, M4 reports & Heartbeat) to the terminal
   and lets you type commands (a, b, both, m1, m2, m3, m4, sp=18, stop, resetcfg)
   interactively at the exact same time!
"""

import argparse
import select
import socket
import sys
import termios
import time

try:
    import serial
except ImportError:
    print("Missing pyserial. Run: pio pkg exec -- python3 scripts/teleplot_bridge.py")
    sys.exit(1)


def disable_hupcl(fd: int) -> None:
    """Clear HUPCL on Linux so closing the port does not pulse DTR/RTS."""
    try:
        attrs = termios.tcgetattr(fd)
        attrs[2] &= ~termios.HUPCL
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
    except Exception:
        pass


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32-S3 Teleplot UDP Bridge + Interactive CLI")
    parser.add_argument("-p", "--port", default="/dev/ttyACM0", help="Serial port (default: /dev/ttyACM0)")
    parser.add_argument("-b", "--baud", type=int, default=115200, help="Baudrate (default: 115200)")
    parser.add_argument("--udp-host", default="127.0.0.1", help="Teleplot UDP host (default: 127.0.0.1)")
    parser.add_argument("--udp-port", type=int, default=47269, help="Teleplot UDP port (default: 47269)")
    args = parser.parse_args()

    udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp_target = (args.udp_host, args.udp_port)

    ser = serial.Serial()
    ser.port = args.port
    ser.baudrate = args.baud
    ser.timeout = 0.02
    ser.dtr = False
    ser.rts = False

    try:
        ser.open()
        disable_hupcl(ser.fileno())
    except Exception as exc:
        print(f"[ERR] Could not open {args.port}: {exc}")
        print("Tip: Make sure 'Serial' is Disconnected in VS Code Teleplot (Teleplot will use UDP localhost:47269 instead!).")
        sys.exit(1)

    print("======================================================================")
    print(f"[OK] Connected to {args.port} @ {args.baud} baud (DTR/RTS reset disabled)")
    print(f"[OK] Streaming graphs -> Teleplot UDP {args.udp_host}:{args.udp_port}")
    print(" -> In VS Code Teleplot: DO NOT click Serial Connect; graphs appear via UDP!")
    print(" -> Type any command below (a, b, both, m1, m2, m3, m4, sp=18.5, stop) + Enter:")
    print("======================================================================")

    udp_batch = []
    last_udp_flush = time.monotonic()

    try:
        while True:
            while ser.in_waiting > 0:
                raw = ser.readline()
                if not raw:
                    break
                line = raw.decode("utf-8", errors="replace").strip()
                if not line:
                    continue
                if line.startswith(">"):
                    # Convert '>var:val' -> 'var:val|g' for Teleplot UDP
                    payload = line[1:]
                    if ":" in payload and "|" not in payload:
                        payload = f"{payload}|g"
                    udp_batch.append(payload)
                else:
                    print(line, flush=True)

            now = time.monotonic()
            if udp_batch and (now - last_udp_flush >= 0.025 or len(udp_batch) >= 16):
                packet = "\n".join(udp_batch).encode("utf-8")
                udp_sock.sendto(packet, udp_target)
                udp_batch.clear()
                last_udp_flush = now

            rlist, _, _ = select.select([sys.stdin], [], [], 0.01)
            if rlist:
                cmd = sys.stdin.readline()
                if not cmd:
                    break
                cmd_clean = cmd.strip()
                if cmd_clean.lower() in ("quit", "exit"):
                    break
                if cmd_clean:
                    ser.write((cmd_clean + "\n").encode("utf-8"))
                    ser.flush()
    except KeyboardInterrupt:
        print("\n[OK] Exiting Teleplot UDP bridge (ESP32-S3 keeps running without reset).")
    finally:
        ser.close()
        udp_sock.close()


if __name__ == "__main__":
    main()
