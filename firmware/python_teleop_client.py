"""
PC / Laptop Teleop & Telemetry Logger for Cursorial Spiky Lizard Robot.

Usage:
  # 1) Control via ESP32 Wi-Fi AP (connect to Wi-Fi SSID: SpikyLizard_AP / pass: lizard1234):
  python python_teleop_client.py --wifi --cmd run --cadence 2.5 --steer 0 --tail 16 --log telem.csv

  # 2) Interactive Wi-Fi keyboard mode:
  python python_teleop_client.py --wifi --interactive

  # 3) Control via USB-UART Serial (require pyserial):
  python python_teleop_client.py --serial COM5 --cmd status
"""
import argparse
import csv
import json
import sys
import time
import urllib.parse
import urllib.request


def wifi_get(host: str, path: str, timeout: float = 2.0):
    url = f"http://{host}{path}"
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def main():
    parser = argparse.ArgumentParser(description="Cursorial Spiky Lizard Robot Teleop & Telemetry Client")
    parser.add_argument("--wifi", action="store_true", help="Connect to ESP32 AP HTTP API (192.168.4.1)")
    parser.add_argument("--host", default="192.168.4.1", help="ESP32 HTTP host IP")
    parser.add_argument("--serial", default="", help="Serial port name (e.g. COM5)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baud rate")
    parser.add_argument("--cmd", default="", choices=["", "run", "stop", "neutral", "status", "sweep"], help="One-shot command")
    parser.add_argument("--cadence", type=float, default=None, help="Trot cadence in Hz (0.25-4.0)")
    parser.add_argument("--steer", type=float, default=None, help="Steering yaw bias in deg (-25..+25)")
    parser.add_argument("--tail", type=float, default=None, help="Tail S-wave amp in deg (0..20)")
    parser.add_argument("--log", default="", help="Optional CSV file path to log telemetry for 10s")
    parser.add_argument("--interactive", action="store_true", help="Interactive command prompt")
    args = parser.parse_args()

    if not args.wifi and not args.serial:
        parser.print_help()
        return

    if args.wifi:
        params = {}
        if args.cmd in ("run", "stop", "neutral"):
            params["mode"] = args.cmd
        if args.cadence is not None:
            params["cadence"] = f"{args.cadence:.2f}"
        if args.steer is not None:
            params["steer"] = f"{args.steer:.1f}"
        if args.tail is not None:
            params["tail"] = f"{args.tail:.1f}"
        if params:
            qs = urllib.parse.urlencode(params)
            print("CMD ->", wifi_get(args.host, f"/api/cmd?{qs}"))

        if args.cmd == "status" or not args.interactive:
            tel = wifi_get(args.host, "/api/telemetry")
            print("TELEMETRY:", json.dumps(tel, indent=2))

        if args.log:
            print(f"Logging telemetry to {args.log} for 10s (Ctrl+C to stop)...")
            with open(args.log, "w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(["t_s", "mode", "vbat", "roll", "pitch", "yaw", "cadence", "steer", "fl", "fr", "rl", "rr"])
                t0 = time.time()
                while time.time() - t0 < 10.0:
                    tel = wifi_get(args.host, "/api/telemetry")
                    hips = tel.get("hips", [0, 0, 0, 0])
                    w.writerow([
                        round(time.time() - t0, 3), tel["mode"], tel["vbat"],
                        tel["roll"], tel["pitch"], tel["yaw"],
                        tel["cadence"], tel["steer"], *hips,
                    ])
                    time.sleep(0.1)

        if args.interactive:
            print("Interactive Wi-Fi CLI: r=run, n=neutral, s=stop, f <hz>, d <steer_deg>, t <tail_deg>, q=quit")
            while True:
                line = input("lizard> ").strip()
                if line == "q":
                    break
                elif line == "r":
                    print(wifi_get(args.host, "/api/cmd?mode=run"))
                elif line == "n":
                    print(wifi_get(args.host, "/api/cmd?mode=neutral"))
                elif line == "s":
                    print(wifi_get(args.host, "/api/cmd?mode=stop"))
                elif line.startswith("f "):
                    print(wifi_get(args.host, f"/api/cmd?cadence={float(line[2:]):.2f}"))
                elif line.startswith("d "):
                    print(wifi_get(args.host, f"/api/cmd?steer={float(line[2:]):.1f}"))
                elif line.startswith("t "):
                    print(wifi_get(args.host, f"/api/cmd?tail={float(line[2:]):.1f}"))
                else:
                    print(wifi_get(args.host, "/api/telemetry"))

    elif args.serial:
        try:
            import serial  # type: ignore
        except ImportError:
            print("pyserial not installed. Run: pip install pyserial", file=sys.stderr)
            sys.exit(1)

        with serial.Serial(args.serial, args.baud, timeout=1.0) as ser:
            time.sleep(0.3)
            cmds = []
            if args.cadence is not None:
                cmds.append(f"cadence {args.cadence:.2f}")
            if args.steer is not None:
                cmds.append(f"steer {args.steer:.1f}")
            if args.tail is not None:
                cmds.append(f"tail {args.tail:.1f}")
            if args.cmd:
                cmds.append(args.cmd)
            for c in cmds:
                ser.write((c + "\n").encode("utf-8"))
                time.sleep(0.05)
                while ser.in_waiting:
                    print(ser.readline().decode("utf-8", errors="replace").rstrip())
            if args.interactive:
                print("Connected to serial CLI. Type commands (e.g. 'run', 'status', 'stop') or 'quit':")
                while True:
                    line = input("serial> ").strip()
                    if line == "quit":
                        break
                    ser.write((line + "\n").encode("utf-8"))
                    time.sleep(0.1)
                    while ser.in_waiting:
                        print(ser.readline().decode("utf-8", errors="replace").rstrip())


if __name__ == "__main__":
    main()
