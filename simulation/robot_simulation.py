#!/usr/bin/env python3
"""
Fuzzy Logic Obstacle Avoidance Simulation & Results Table Generator
Course: EEE 2420 - Artificial Intelligence and Logic
"""

import argparse
import time
from fuzzy_controller import FuzzyLogicController


def print_table():
    """Prints the complete distance-to-speed response table over [0, 200] cm."""
    header = (
        f"| {'Dist (cm)':^9} | {'mu_Near':^7} | {'mu_Med':^7} | {'mu_Far':^7} | "
        f"{'Active Rules':^29} | {'Speed%':^7} | {'PWM8':^4} | {'PCA12':^5} | {'Robot State':^21} |"
    )
    sep = "-" * len(header)
    print("\n" + "=" * len(header))
    print("FUZZY LOGIC CONTROLLER (KS0489 4WD) — EXPECTED OUTPUTS TABLE".center(len(header)))
    print("=" * len(header))
    print(header)
    print(sep)

    test_points = [10.0, 20.0, 25.0, 35.0, 50.0, 65.0, 80.0, 95.0, 110.0, 125.0, 140.0, 170.0, 200.0]

    for d in test_points:
        r = FuzzyLogicController.compute(d)
        print(
            f"| {d:9.1f} | {r.mu_near:7.3f} | {r.mu_medium:7.3f} | {r.mu_far:7.3f} | "
            f"{r.active_rules:<29} | {r.speed_percent:6.1f}% | {r.pwm_value:4d} | "
            f"{r.pca12_value:5d} | {r.state_label:<21} |"
        )

    print(sep + "\n")


def simulate_approach():
    """Simulates approaching an obstacle from 200 cm down to 10 cm and backing away."""
    print("\n" + "=" * 96)
    print("SIMULATION: OBSTACLE APPROACH & WITHDRAWAL (0..200 cm)".center(96))
    print("=" * 96 + "\n")

    distances = [200.0, 160.0, 140.0, 125.0, 110.0, 95.0, 80.0, 65.0, 50.0, 35.0, 25.0, 20.0, 10.0]

    print(">>> Approaching obstacle (Continuous Fuzzy Deceleration):")
    for d in distances:
        r = FuzzyLogicController.compute(d)
        filled = int(round(r.speed_percent / 2.5))
        bar = "█" * filled + "░" * (40 - filled)
        status = "STOP " if r.is_stopped else f"{r.speed_percent:5.1f}%"
        print(
            f"d={d:5.1f}cm | N={r.mu_near:.2f} M={r.mu_medium:.2f} F={r.mu_far:.2f} | "
            f"[{bar}] {status} | PWM8:{r.pwm_value:3d} PCA12:{r.pca12_value:4d}"
        )
        time.sleep(0.03)

    print("\n>>> Obstacle moving away (Smooth Fuzzy Acceleration):")
    for d in reversed(distances):
        r = FuzzyLogicController.compute(d)
        filled = int(round(r.speed_percent / 2.5))
        bar = "█" * filled + "░" * (40 - filled)
        status = "STOP " if r.is_stopped else f"{r.speed_percent:5.1f}%"
        print(
            f"d={d:5.1f}cm | N={r.mu_near:.2f} M={r.mu_medium:.2f} F={r.mu_far:.2f} | "
            f"[{bar}] {status} | PWM8:{r.pwm_value:3d} PCA12:{r.pca12_value:4d}"
        )
        time.sleep(0.03)

    print("\nSimulation complete.\n")


def main():
    parser = argparse.ArgumentParser(description="FLC Simulation & Expected Outputs Generator")
    parser.add_argument("--table", action="store_true", help="Print expected outputs table only")
    parser.add_argument("--demo", action="store_true", help="Run obstacle approach demo only")
    args = parser.parse_args()

    if args.table and not args.demo:
        print_table()
    elif args.demo and not args.table:
        simulate_approach()
    else:
        print_table()
        simulate_approach()


if __name__ == "__main__":
    main()
