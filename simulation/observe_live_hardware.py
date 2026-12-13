#!/usr/bin/env python3
"""
Live Serial Hardware Observer & Fuzzy Logic Telemetry Monitor
Keyestudio KS0489 4WD Robot (Arduino Uno R3 + PCA9685 @ I2C 0x47 + HC-SR04 D12/D13)

Usage:
    python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --frames 20
    python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --bench --frames 30
    python3 simulation/observe_live_hardware.py --port /dev/ttyUSB0 --self-test
"""

import argparse
import os
import re
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "simulation"))

from fuzzy_controller import FuzzyLogicController  # noqa: E402


VERBOSE_PATTERN = re.compile(
    r"d=\s*([\d.]+)cm \| MF\[N=([\d.]+) M=([\d.]+) F=([\d.]+)\] \| "
    r"Rules\[([^\]]+)\] \| Out:\s*([\d.]+)% PWM8=\s*(\d+) PCA12=\s*(\d+) \| (\S+)"
)


def bar(val: float, max_val: float = 100.0, width: int = 20) -> str:
    ratio = max(0.0, min(1.0, val / max_val)) if max_val > 0 else 0.0
    filled = int(round(ratio * width))
    return "█" * filled + "░" * (width - filled)


def read_lines(ser, duration_s: float) -> list[str]:
    lines = []
    t0 = time.time()
    while time.time() - t0 < duration_s:
        raw = ser.readline().decode("utf-8", errors="replace").strip()
        if raw:
            lines.append(raw)
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(description="Live KS0489 Fuzzy Logic Telemetry Monitor")
    parser.add_argument("--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    parser.add_argument("--baud", type=int, default=9600, help="Baud rate (default: 9600)")
    parser.add_argument("--frames", type=int, default=20, help="Telemetry frames to display")
    parser.add_argument("--bench", action="store_true", help="Send 'P' to pause motors during live sensor demo")
    parser.add_argument("--self-test", action="store_true", help="Send 'Z' and verify live MCU math vs Python")
    args = parser.parse_args()

    try:
        import serial  # type: ignore
    except ImportError:
        print("ERROR: pyserial is required (pip install pyserial)", file=sys.stderr)
        return 1

    ser = serial.Serial(args.port, args.baud, timeout=0.3)
    time.sleep(2.2)

    if args.bench:
        ser.write(b"P")
        time.sleep(0.2)

    boot_lines = read_lines(ser, 1.0)
    ser.write(b"K")
    diag_lines = read_lines(ser, 0.8)
    combined = "\n".join(boot_lines + diag_lines)

    mcu_ok = ("FUZZY ROBOT READY" in combined) or ("d=" in combined) or ("DRIVER:" in combined)
    pca_ok = ("0x47" in combined) or ("0x40" in combined)
    hcsr_ok = "HCSR04(D12/D13)" in combined

    print("=" * 94)
    print("LIVE KS0489 HARDWARE DIAGNOSTIC SUMMARY".center(94))
    print("=" * 94)
    print(f"  [{'PASS' if mcu_ok else 'FAIL'}] Serial Link       : {args.port} @ {args.baud} baud")
    print(f"  [{'PASS' if pca_ok else 'WARN'}] Motor Driver      : Keyestudio KS0489 PCA9685 @ I2C 0x47")
    print(f"  [{'PASS' if hcsr_ok else 'FAIL'}] Ultrasonic Sensor : HC-SR04 on D12 (TRIG) / D13 (ECHO)")
    print("-" * 94)
    for ln in diag_lines:
        print("  ", ln)

    if args.self_test:
        print("\n" + "=" * 94)
        print("LIVE ATmega328P SELF-TEST VERIFICATION ('Z')".center(94))
        print("=" * 94)
        ser.write(b"Z")
        table_lines = read_lines(ser, 2.0)
        checked = 0
        mismatches = 0
        for ln in table_lines:
            m = VERBOSE_PATTERN.search(ln)
            if not m:
                continue
            d = float(m.group(1))
            spd = float(m.group(6))
            pwm8 = int(m.group(7))
            pca12 = int(m.group(8))
            ref = FuzzyLogicController.compute(d)
            ok = abs(spd - ref.speed_percent) <= 0.15 and pwm8 == ref.pwm_value and pca12 == ref.pca12_value
            checked += 1
            if not ok:
                mismatches += 1
            print(f"  [{'PASS' if ok else 'FAIL'}] {ln}")
        print(f"Verified {checked} MCU rows against Python model ({mismatches} mismatches).")

    print("\n" + "=" * 94)
    print(f"LIVE FUZZY LOGIC STREAM ({args.frames} FRAMES) — Move an obstacle from 150 cm to 15 cm".center(94))
    print("=" * 94)

    captured = 0
    while captured < args.frames:
        raw = ser.readline().decode("utf-8", errors="replace").strip()
        if not raw:
            continue
        m = VERBOSE_PATTERN.search(raw)
        if m:
            captured += 1
            dist = float(m.group(1))
            mn, mm, mf = float(m.group(2)), float(m.group(3)), float(m.group(4))
            rules = m.group(5)
            spd = float(m.group(6))
            pwm8 = int(m.group(7))
            pca12 = int(m.group(8))
            state = m.group(9)
            print(
                f"[{captured:2d}] d={dist:5.1f}cm | N:{mn:.2f} M:{mm:.2f} F:{mf:.2f} | "
                f"[{bar(spd, 100.0, 20)}] {spd:5.1f}% (PWM8={pwm8:3d}, PCA12={pca12:4d}) | "
                f"{rules} | {state}"
            )

    ser.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
