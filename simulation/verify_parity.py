#!/usr/bin/env python3
"""
Cross-language verification between C++ firmware/include/FuzzyLogicController.h
and Python simulation/fuzzy_controller.py (FuzzyLogicController2M), plus a 24-step
visual obstacle approach/withdrawal simulation for the KS0489 PCA9685 4WD robot.
"""

import os
import subprocess
import sys
import tempfile

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "simulation"))

from fuzzy_controller import FuzzyLogicController2M  # noqa: E402


CPP_HARNESS = r'''
#include <iostream>
#include <iomanip>
#include "firmware/include/FuzzyLogicController.h"

int main() {
    float dists[] = {0, 5, 10, 15, 20, 21, 25, 30, 40, 50, 60, 80, 100, 120, 140, 150, 160, 180, 200};
    for (float d : dists) {
        FLCResult r = FuzzyLogicController::compute(d);
        std::cout << std::fixed << std::setprecision(3)
                  << d << "," << r.membership.muNear << ","
                  << r.membership.muMedium << "," << r.membership.muFar << ","
                  << r.speedPercent << "," << r.pwmValue << "," << r.isStopped << "\n";
    }
    return 0;
}
'''


def progress_bar(pct: float, width: int = 30) -> str:
    filled = int(round(max(0.0, min(100.0, pct)) / 100.0 * width))
    return "█" * filled + "░" * (width - filled)


def verify_cpp_python_parity() -> None:
    print("=== C++ FuzzyLogicController.h <-> Python FuzzyLogicController2M Parity Check ===")
    with tempfile.TemporaryDirectory() as tmpdir:
        src = os.path.join(tmpdir, "test_flc.cpp")
        exe = os.path.join(tmpdir, "test_flc")
        with open(src, "w", encoding="utf-8") as fh:
            fh.write(CPP_HARNESS)
        subprocess.run(["g++", "-O2", f"-I{REPO_ROOT}", src, "-o", exe], check=True)
        lines = subprocess.check_output([exe], text=True).strip().splitlines()

    print("Dist(cm) | C++ muN/muM/muF | C++ Spd%/PWM | Py2M Spd%/PWM | Match")
    print("-" * 72)
    for line in lines:
        d_s, mn, mm, mf, spd_s, pwm_s, _ = line.split(",")
        d, spd, pwm = float(d_s), float(spd_s), int(pwm_s)
        py = FuzzyLogicController2M.compute(d)
        ok = abs(spd - py.speed_percent) < 0.05 and pwm == py.pwm_value
        print(
            f"{d:7.1f}  | {float(mn):.2f}/{float(mm):.2f}/{float(mf):.2f}  |"
            f" {spd:5.1f}% / {pwm:3d} | {py.speed_percent:5.1f}% / {py.pwm_value:3d}  |"
            f" {'PASS' if ok else 'FAIL'}"
        )
        if not ok:
            raise AssertionError(f"Parity mismatch at d={d} cm")
    print(f"\nALL {len(lines)}/{len(lines)} C++ <-> PYTHON PARITY CHECKS PASSED!\n")


def run_ks0489_trajectory() -> None:
    print("=== KS0489 4WD (PCA9685 12-bit) OBSTACLE APPROACH & WITHDRAWAL SIMULATION ===")
    trajectory = [
        200, 180, 160, 150, 140, 120, 100, 80, 60, 50, 40, 30, 25, 21, 20, 15, 10, 5,
        15, 25, 50, 100, 150, 200,
    ]
    for step, d in enumerate(trajectory, 1):
        r = FuzzyLogicController2M.compute(d)
        if d <= 20:
            fw_spd = 0.0
            state = "BRAKE / EVADE"
        else:
            den = r.mu_near + r.mu_medium + r.mu_far
            fw_spd = ((r.mu_near * 30.0 + r.mu_medium * 65.0 + r.mu_far * 100.0) / den) if den > 1e-6 else 0.0
            state = "CRUISE"
        pwm8 = int(round((fw_spd / 100.0) * 255.0))
        pca12 = int(round(pwm8 * 3200.0 / 255.0))
        print(
            f"Step {step:2d} | Dist:{d:5.1f}cm | [{progress_bar(fw_spd)}] {fw_spd:5.1f}% |"
            f" PWM8:{pwm8:3d} | PCA12:{pca12:4d} | {state}"
        )


if __name__ == "__main__":
    verify_cpp_python_parity()
    run_ks0489_trajectory()
