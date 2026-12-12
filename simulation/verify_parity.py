#!/usr/bin/env python3
"""
Cross-language parity and property verification between:
  1. firmware/include/FuzzyLogicController.h
  2. firmware/keyes_robot_bluetooth_fuzzy/FuzzyLogicController.h (exact byte sync)
  3. simulation/fuzzy_controller.py (Python reference model)

Also verifies:
  - Strict monotonicity across the active deceleration band (20 cm, 140 cm) (no flat plateaus)
  - Mandatory safety stop for all d <= 20 cm
  - Exact 8-bit PWM and 12-bit KS0489 PCA9685 PWM parity
"""

import filecmp
import os
import subprocess
import sys
import tempfile

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "simulation"))

from fuzzy_controller import FuzzyLogicController  # noqa: E402


CPP_HARNESS = r'''
#include <iostream>
#include <iomanip>
#include "firmware/include/FuzzyLogicController.h"

int main() {
    float dists[] = {
        0, 5, 10, 15, 20, 21, 25, 30, 35, 40, 50, 60, 65, 70, 80,
        90, 95, 100, 110, 120, 125, 130, 140, 150, 160, 180, 200
    };
    for (float d : dists) {
        FLCResult r = FuzzyLogicController::compute(d);
        std::cout << std::fixed << std::setprecision(4)
                  << d << "," << r.membership.muNear << ","
                  << r.membership.muMedium << "," << r.membership.muFar << ","
                  << r.speedPercent << "," << r.pwmValue << ","
                  << r.pca12Value << "," << (r.isStopped ? 1 : 0) << "\n";
    }
    return 0;
}
'''


def progress_bar(pct: float, width: int = 30) -> str:
    filled = int(round(max(0.0, min(100.0, pct)) / 100.0 * width))
    return "█" * filled + "░" * (width - filled)


def verify_header_sync() -> None:
    src_h = os.path.join(REPO_ROOT, "firmware", "include", "FuzzyLogicController.h")
    sketch_h = os.path.join(
        REPO_ROOT, "firmware", "keyes_robot_bluetooth_fuzzy", "FuzzyLogicController.h"
    )
    if not os.path.exists(sketch_h):
        raise FileNotFoundError(f"Missing synced sketch header: {sketch_h}")
    if not filecmp.cmp(src_h, sketch_h, shallow=False):
        raise AssertionError(
            "Header drift detected: firmware/include/FuzzyLogicController.h differs from "
            "firmware/keyes_robot_bluetooth_fuzzy/FuzzyLogicController.h"
        )
    print("[PASS] Header Sync: firmware/include/FuzzyLogicController.h == sketch copy")


def verify_cpp_python_parity() -> None:
    print("\n=== C++ FuzzyLogicController.h <-> Python FuzzyLogicController Parity Check ===")
    with tempfile.TemporaryDirectory() as tmpdir:
        src = os.path.join(tmpdir, "test_flc.cpp")
        exe = os.path.join(tmpdir, "test_flc")
        with open(src, "w", encoding="utf-8") as fh:
            fh.write(CPP_HARNESS)
        subprocess.run(["g++", "-O2", f"-I{REPO_ROOT}", src, "-o", exe], check=True)
        lines = subprocess.check_output([exe], text=True).strip().splitlines()

    print("Dist(cm) | C++ muN/muM/muF | C++ Spd%/PWM8/PCA12 | Py  Spd%/PWM8/PCA12 | Match")
    print("-" * 82)
    for line in lines:
        d_s, mn, mm, mf, spd_s, pwm_s, pca_s, stp_s = line.split(",")
        d = float(d_s)
        spd = float(spd_s)
        pwm = int(pwm_s)
        pca = int(pca_s)
        stp = bool(int(stp_s))
        py = FuzzyLogicController.compute(d)

        ok = (
            abs(float(mn) - py.mu_near) < 1e-3
            and abs(float(mm) - py.mu_medium) < 1e-3
            and abs(float(mf) - py.mu_far) < 1e-3
            and abs(spd - py.speed_percent) < 0.02
            and pwm == py.pwm_value
            and pca == py.pca12_value
            and stp == py.is_stopped
        )
        print(
            f"{d:7.1f}  | {float(mn):.2f}/{float(mm):.2f}/{float(mf):.2f}  |"
            f" {spd:5.1f}% / {pwm:3d} / {pca:4d}  |"
            f" {py.speed_percent:5.1f}% / {py.pwm_value:3d} / {py.pca12_value:4d}  |"
            f" {'PASS' if ok else 'FAIL'}"
        )
        if not ok:
            raise AssertionError(f"Parity mismatch at d={d} cm")
    print(f"\n[PASS] ALL {len(lines)}/{len(lines)} C++ <-> PYTHON PARITY CHECKS PASSED!")


def verify_monotonicity_and_safety() -> None:
    print("\n=== Safety Cutoff & Plateau-Free Monotonicity Check ===")
    # Safety check: all d <= 20 cm must yield 0 speed and is_stopped=True
    for d in range(0, 21):
        r = FuzzyLogicController.compute(float(d))
        assert r.is_stopped and r.speed_percent == 0.0 and r.pwm_value == 0 and r.pca12_value == 0

    # Strict monotonicity across (21..140) cm: every 1 cm increase strictly increases speed
    prev_speed = FuzzyLogicController.compute(21.0).speed_percent
    assert prev_speed >= 30.0
    for d in range(22, 141):
        cur_speed = FuzzyLogicController.compute(float(d)).speed_percent
        if cur_speed <= prev_speed:
            raise AssertionError(f"Non-monotonic / flat plateau detected at d={d} cm ({prev_speed} -> {cur_speed})")
        prev_speed = cur_speed

    # Clear corridor check: 140..200 cm must be 100% full speed
    for d in range(140, 201, 10):
        r = FuzzyLogicController.compute(float(d))
        assert abs(r.speed_percent - 100.0) < 1e-6 and r.pwm_value == 255 and r.pca12_value == 3200

    print("[PASS] Safety stop holds for all d in [0, 20] cm")
    print("[PASS] Speed increases strictly monotonically from 21 cm to 140 cm (ZERO flat plateaus)")
    print("[PASS] Full speed (100%, PWM8=255, PCA12=3200) holds for all d in [140, 200] cm")


def run_ks0489_trajectory() -> None:
    print("\n=== KS0489 4WD (PCA9685 12-bit) 24-Step Approach & Withdrawal Trajectory ===")
    trajectory = [
        200, 170, 140, 130, 120, 110, 100, 90, 80, 70, 60, 50, 40, 30, 25, 21, 20, 10,
        25, 50, 80, 110, 140, 200,
    ]
    for step, d in enumerate(trajectory, 1):
        r = FuzzyLogicController.compute(float(d))
        print(
            f"Step {step:2d} | d={d:5.1f}cm | N={r.mu_near:.2f} M={r.mu_medium:.2f} F={r.mu_far:.2f} | "
            f"[{progress_bar(r.speed_percent)}] {r.speed_percent:5.1f}% | "
            f"PWM8:{r.pwm_value:3d} | PCA12:{r.pca12_value:4d} | {r.state_label}"
        )


if __name__ == "__main__":
    verify_header_sync()
    verify_cpp_python_parity()
    verify_monotonicity_and_safety()
    run_ks0489_trajectory()
