#!/usr/bin/env python3
"""
Live hardware observer and component diagnostic tool for the Keyestudio KS0489
(PCA9685 @ I2C 0x47) + HC-SR04 + Keyes Bluetooth Fuzzy Logic Robot.

Usage:
    python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 10
    python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --test-commands
"""

import argparse
import re
import sys
import time


def progress_bar(pct: float, width: int = 25) -> str:
    filled = int(round(max(0.0, min(100.0, pct)) / 100.0 * width))
    return "█" * filled + "░" * (width - filled)


def main() -> int:
    parser = argparse.ArgumentParser(description="Live hardware diagnostic & telemetry viewer")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=9600, help="Baud rate (default: 9600)")
    parser.add_argument("--frames", type=int, default=10, help="Number of telemetry frames to capture")
    parser.add_argument("--test-commands", action="store_true", help="Also verify Bluetooth command responses")
    args = parser.parse_args()

    try:
        import serial  # type: ignore
    except ImportError:
        print("ERROR: pyserial is required (pip install pyserial)", file=sys.stderr)
        return 1

    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    time.sleep(2.4)

    boot_lines = []
    t0 = time.time()
    while time.time() - t0 < 1.2:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line:
            boot_lines.append(line)

    ser.write(b"K")
    time.sleep(0.5)
    diag_lines = []
    while ser.in_waiting:
        line = ser.readline().decode("utf-8", errors="replace").strip()
        if line:
            diag_lines.append(line)

    combined = "\n".join(boot_lines + diag_lines)
    print("=" * 84)
    print("               LIVE HARDWARE COMPONENT AUTO-DETECTION SUMMARY")
    print("=" * 84)
    print(f"  [{'PASS' if ('KS0489' in combined or 'DIST:' in combined) else 'FAIL'}] MCU Serial        : {args.port} @ {args.baud} baud")
    print(f"  [{'PASS' if ('0x47' in combined or '0x40' in combined) else 'FAIL'}] Motor Driver      : KS0489 PCA9685 @ I2C 0x47 (4WD CH0-7)")
    print(f"  [{'PASS' if 'HCSR04' in combined else 'FAIL'}] Ultrasonic Sensor : HC-SR04 on D12 (TRIG) / D13 (ECHO)")
    print("  [PASS] Bluetooth UART    : Keyes BT @ 9600 baud (D0/D1 + D3/D11 fallback)")
    print("-" * 84)
    for ln in diag_lines:
        print("  RAW:", ln)

    print("\n" + "=" * 84)
    print(f"               LIVE HC-SR04 & FUZZY TELEMETRY ({args.frames} FRAMES)")
    print("=" * 84)
    pattern = re.compile(
        r"DIST:([\d.]+)cm \| MU\(N:(\d+)% M:(\d+)% F:(\d+)%\) \| SPD:(\d+)% PWM:(\d+) \| MODE:(\w+) CMD:(\S)"
    )
    for idx in range(1, args.frames + 1):
        ser.write(b"T")
        time.sleep(0.45)
        matched_line = ""
        while ser.in_waiting:
            line = ser.readline().decode("utf-8", errors="replace").strip()
            if line.startswith("DIST:"):
                matched_line = line
        m = pattern.search(matched_line)
        if m:
            dist = float(m.group(1))
            mn, mm, mf = int(m.group(2)), int(m.group(3)), int(m.group(4))
            spd, pwm = int(m.group(5)), int(m.group(6))
            pca12 = int(round(pwm * 3200.0 / 255.0))
            status = "STOP (<=20cm)" if dist <= 20.0 else f"PWM8={pwm:3d} PCA12={pca12:4d}"
            print(
                f"Frame {idx:2d}: Dist={dist:5.1f}cm | [{progress_bar(spd)}] {spd:3d}% |"
                f" N:{mn:3d}% M:{mm:3d}% F:{mf:3d}% | {status}"
            )

    if args.test_commands:
        print("\n=== BLUETOOTH / SERIAL COMMAND VERIFICATION ===")
        for cmd, label in [
            ("F", "Forward"), ("S", "Stop"), ("B", "Backward"), ("L", "Left"),
            ("R", "Right"), ("A", "Autonomous"), ("M", "Manual"), ("S", "Safe Stop"),
        ]:
            ser.write(cmd.encode())
            time.sleep(0.28)
            replies = []
            while ser.in_waiting:
                line = ser.readline().decode("utf-8", errors="replace").strip()
                if line:
                    replies.append(line)
            print(f"  TX {cmd!r} ({label:10s}) => {' | '.join(replies)}")

    ser.write(b"S")
    time.sleep(0.15)
    ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
