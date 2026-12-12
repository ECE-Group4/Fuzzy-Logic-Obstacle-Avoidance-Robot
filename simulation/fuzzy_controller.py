#!/usr/bin/env python3
"""
Fuzzy Logic Controller (FLC) Reference Model for the Keyestudio KS0489 4WD Robot.
Course: EEE 2420 - Artificial Intelligence and Logic

Matches firmware/include/FuzzyLogicController.h exactly:
  - Universe of Discourse : d in [0, 200] cm
  - Input MFs (Triangular): Near (0, 0, 80), Medium (20, 80, 140), Far (80, 140, 140)
  - Output Consequents    : Slow = 30%, Medium = 60%, Fast = 100%
  - Safety Stop Threshold : d <= 20 cm -> Speed = 0%, PWM8 = 0, PCA12 = 0
  - PCA9685 12-bit Cap    : 3200 / 4095 (~78.1%) to protect 6V TT motors on 2S Li-ion
"""

from dataclasses import dataclass
import math
from typing import Tuple


@dataclass
class FLCResult:
    raw_distance: float
    clamped_distance: float
    mu_near: float
    mu_medium: float
    mu_far: float
    rule1_near_slow: float
    rule2_med_medium: float
    rule3_far_fast: float
    active_rules: str
    speed_percent: float
    pwm_value: int       # 8-bit PWM (0..255)
    pca12_value: int     # KS0489 PCA9685 12-bit PWM (0..3200)
    is_stopped: bool
    state_label: str


class FuzzyLogicController:
    """Unified KS0489 4WD Fuzzy Logic Controller (Universe: [0, 200] cm, Stop <= 20 cm)."""

    NEAR_PARAMS = (0.0, 0.0, 80.0)      # Left-shoulder triangle (a, b, c)
    MED_PARAMS  = (20.0, 80.0, 140.0)   # Symmetric triangle (a, b, c)
    FAR_PARAMS  = (80.0, 140.0, 140.0)  # Right-shoulder triangle (a, b, c)

    SPEED_SLOW   = 30.0   # 30% (above 4WD 1:48 TT gearbox stall threshold)
    SPEED_MEDIUM = 60.0   # 60%
    SPEED_FAST   = 100.0  # 100%

    STOP_DISTANCE_CM  = 20.0
    MAX_DISTANCE_CM   = 200.0
    PCA_MAX_MOTOR_PWM = 3200

    @staticmethod
    def trimf(x: float, a: float, b: float, c: float) -> float:
        if x <= a or x >= c:
            return 0.0
        if x == b:
            return 1.0
        if a < x < b:
            return (x - a) / (b - a)
        return (c - x) / (c - b)

    @staticmethod
    def trimf_left(x: float, b: float, c: float) -> float:
        if x <= b:
            return 1.0
        if x >= c:
            return 0.0
        return (c - x) / (c - b)

    @staticmethod
    def trimf_right(x: float, a: float, b: float) -> float:
        if x <= a:
            return 0.0
        if x >= b:
            return 1.0
        return (x - a) / (b - a)

    @staticmethod
    def round_half_up(val: float) -> int:
        if val <= 0.0:
            return 0
        return int(math.floor(val + 0.5))

    @classmethod
    def map_pwm8_to_pca12(cls, pwm8: int) -> int:
        if pwm8 <= 0:
            return 0
        if pwm8 >= 255:
            return cls.PCA_MAX_MOTOR_PWM
        return (pwm8 * cls.PCA_MAX_MOTOR_PWM) // 255

    @classmethod
    def fuzzify(cls, d: float) -> Tuple[float, float, float]:
        d_clamped = max(0.0, min(cls.MAX_DISTANCE_CM, float(d)))
        mu_near   = cls.trimf_left(d_clamped, cls.NEAR_PARAMS[1], cls.NEAR_PARAMS[2])
        mu_medium = cls.trimf(d_clamped, cls.MED_PARAMS[0], cls.MED_PARAMS[1], cls.MED_PARAMS[2])
        mu_far    = cls.trimf_right(d_clamped, cls.FAR_PARAMS[0], cls.FAR_PARAMS[1])
        return mu_near, mu_medium, mu_far

    @classmethod
    def compute(cls, distance_cm: float) -> FLCResult:
        raw_d = float(distance_cm)
        d = max(0.0, min(cls.MAX_DISTANCE_CM, raw_d))

        mu_near, mu_medium, mu_far = cls.fuzzify(d)

        if d <= cls.STOP_DISTANCE_CM:
            return FLCResult(
                raw_distance=raw_d,
                clamped_distance=d,
                mu_near=mu_near,
                mu_medium=mu_medium,
                mu_far=mu_far,
                rule1_near_slow=mu_near,
                rule2_med_medium=mu_medium,
                rule3_far_fast=mu_far,
                active_rules="SAFETY_STOP (d<=20cm)",
                speed_percent=0.0,
                pwm_value=0,
                pca12_value=0,
                is_stopped=True,
                state_label="SAFETY STOP & EVADE",
            )

        fired = []
        if mu_near > 1e-6:
            fired.append("R1(Near->30%)")
        if mu_medium > 1e-6:
            fired.append("R2(Med->60%)")
        if mu_far > 1e-6:
            fired.append("R3(Far->100%)")
        active_rules = " + ".join(fired) if fired else "NONE"

        numerator = (
            mu_near * cls.SPEED_SLOW
            + mu_medium * cls.SPEED_MEDIUM
            + mu_far * cls.SPEED_FAST
        )
        denominator = mu_near + mu_medium + mu_far
        speed_pct = (numerator / denominator) if denominator > 1e-6 else 0.0
        speed_pct = max(0.0, min(100.0, speed_pct))

        pwm8 = max(0, min(255, cls.round_half_up((speed_pct / 100.0) * 255.0)))
        pca12 = cls.map_pwm8_to_pca12(pwm8)

        if d < 80.0:
            state = "NEAR-MED DECELERATION"
        elif abs(d - 80.0) < 1e-6:
            state = "MEDIUM CRUISE (PEAK)"
        elif d < 140.0:
            state = "MED-FAR TRANSITION"
        else:
            state = "FAST CRUISE (CLEAR)"

        return FLCResult(
            raw_distance=raw_d,
            clamped_distance=d,
            mu_near=mu_near,
            mu_medium=mu_medium,
            mu_far=mu_far,
            rule1_near_slow=mu_near,
            rule2_med_medium=mu_medium,
            rule3_far_fast=mu_far,
            active_rules=active_rules,
            speed_percent=speed_pct,
            pwm_value=pwm8,
            pca12_value=pca12,
            is_stopped=False,
            state_label=state,
        )


if __name__ == "__main__":
    # Self-checks for key reference points
    r20 = FuzzyLogicController.compute(20.0)
    r50 = FuzzyLogicController.compute(50.0)
    r80 = FuzzyLogicController.compute(80.0)
    r110 = FuzzyLogicController.compute(110.0)
    r140 = FuzzyLogicController.compute(140.0)

    print(f"d= 20cm -> Speed={r20.speed_percent:5.1f}% | PWM8={r20.pwm_value:3d} | PCA12={r20.pca12_value:4d} | {r20.active_rules}")
    print(f"d= 50cm -> Speed={r50.speed_percent:5.1f}% | PWM8={r50.pwm_value:3d} | PCA12={r50.pca12_value:4d} | {r50.active_rules}")
    print(f"d= 80cm -> Speed={r80.speed_percent:5.1f}% | PWM8={r80.pwm_value:3d} | PCA12={r80.pca12_value:4d} | {r80.active_rules}")
    print(f"d=110cm -> Speed={r110.speed_percent:5.1f}% | PWM8={r110.pwm_value:3d} | PCA12={r110.pca12_value:4d} | {r110.active_rules}")
    print(f"d=140cm -> Speed={r140.speed_percent:5.1f}% | PWM8={r140.pwm_value:3d} | PCA12={r140.pca12_value:4d} | {r140.active_rules}")

    assert r20.pwm_value == 0 and r20.is_stopped
    assert abs(r50.speed_percent - (330.0 / 7.0)) < 1e-6 and r50.pwm_value == 120
    assert abs(r80.speed_percent - 60.0) < 1e-6 and r80.pwm_value == 153
    assert abs(r110.speed_percent - 80.0) < 1e-6 and r110.pwm_value == 204
    assert abs(r140.speed_percent - 100.0) < 1e-6 and r140.pwm_value == 255 and r140.pca12_value == 3200
    print("ALL PYTHON SELF-TESTS PASSED!")
