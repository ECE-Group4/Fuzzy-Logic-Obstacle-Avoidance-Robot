#ifndef FUZZY_LOGIC_CONTROLLER_H
#define FUZZY_LOGIC_CONTROLLER_H

#include <math.h>
#include <stdint.h>

/**
 * Fuzzy Logic Controller (FLC) for Obstacle Avoidance Robot
 * Course: EEE 2420 - Artificial Intelligence and Logic
 *
 * Implements Triangular Membership Functions (Near, Medium, Far),
 * a 3-rule linguistic rule base with a 20 cm safety stop threshold,
 * and Weighted Average Defuzzification mapped to 8-bit PWM (0..255)
 * and Keyestudio KS0489 PCA9685 12-bit PWM (0..3200).
 */

struct FuzzyMembership {
    float muNear;
    float muMedium;
    float muFar;
};

struct FuzzyRules {
    float rule1NearSlow;    // R1: IF Distance is Near   THEN Speed is Slow   (30%)
    float rule2MedMedium;   // R2: IF Distance is Medium THEN Speed is Medium (60%)
    float rule3FarFast;     // R3: IF Distance is Far    THEN Speed is Fast   (100%)
    bool  safetyStopActive; // Safety override: d <= 20 cm -> Stop (0%)
};

struct FLCResult {
    float           distanceCm;
    FuzzyMembership membership;
    FuzzyRules      rules;
    float           speedPercent;
    int             pwmValue;   // 8-bit PWM (0..255)
    uint16_t        pca12Value; // KS0489 PCA9685 12-bit PWM (0..3200)
    bool            isStopped;
};

class FuzzyLogicController {
public:
    // Universe of Discourse & Safety Stop Threshold (cm)
    static constexpr float STOP_DISTANCE_CM = 20.0f;
    static constexpr float MAX_DISTANCE_CM  = 200.0f;

    // Input Triangular Membership Function Parameters (cm)
    // Continuous overlap across (20, 140) cm eliminates flat speed plateaus:
    //   Near   : Left-shoulder triangle  (0,   0,  80)
    //   Medium : Symmetric triangle      (20, 80, 140)
    //   Far    : Right-shoulder triangle (80, 140, 140)
    static constexpr float NEAR_PEAK  = 0.0f;
    static constexpr float NEAR_RIGHT = 80.0f;

    static constexpr float MED_LEFT   = 20.0f;
    static constexpr float MED_PEAK   = 80.0f;
    static constexpr float MED_RIGHT  = 140.0f;

    static constexpr float FAR_LEFT   = 80.0f;
    static constexpr float FAR_PEAK   = 140.0f;

    // Output Speed Consequent Singletons (%)
    // Slow = 30% stays above the 4WD 1:48 TT gearbox stall threshold.
    static constexpr float SPEED_SLOW   = 30.0f;
    static constexpr float SPEED_MEDIUM = 60.0f;
    static constexpr float SPEED_FAST   = 100.0f;

    // KS0489 PCA9685 12-bit PWM cap (3200/4095 ~= 78.1%) to protect 6V TT motors on 2S 18650 cells
    static constexpr uint16_t PCA_MAX_MOTOR_PWM = 3200;

    static float trimf(float x, float a, float b, float c) {
        if (x <= a || x >= c) return 0.0f;
        if (x == b) return 1.0f;
        if (x > a && x < b) return (x - a) / (b - a);
        return (c - x) / (c - b);
    }

    static float trimfLeft(float x, float b, float c) {
        if (x <= b) return 1.0f;
        if (x >= c) return 0.0f;
        return (c - x) / (c - b);
    }

    static float trimfRight(float x, float a, float b) {
        if (x <= a) return 0.0f;
        if (x >= b) return 1.0f;
        return (x - a) / (b - a);
    }

    static int roundHalfUp(float val) {
        if (val <= 0.0f) return 0;
        return (int)floorf(val + 0.5f);
    }

    static uint16_t mapPwm8ToPca12(int pwm8) {
        if (pwm8 <= 0) return 0;
        if (pwm8 >= 255) return PCA_MAX_MOTOR_PWM;
        return (uint16_t)(((uint32_t)pwm8 * (uint32_t)PCA_MAX_MOTOR_PWM) / 255UL);
    }

    static FuzzyMembership fuzzify(float distanceCm) {
        float d = distanceCm;
        if (d < 0.0f) d = 0.0f;
        if (d > MAX_DISTANCE_CM) d = MAX_DISTANCE_CM;

        FuzzyMembership mem;
        mem.muNear   = trimfLeft(d, NEAR_PEAK, NEAR_RIGHT);
        mem.muMedium = trimf(d, MED_LEFT, MED_PEAK, MED_RIGHT);
        mem.muFar    = trimfRight(d, FAR_LEFT, FAR_PEAK);
        return mem;
    }

    static FLCResult compute(float distanceCm) {
        FLCResult result;
        float d = distanceCm;
        if (d < 0.0f) d = 0.0f;
        if (d > MAX_DISTANCE_CM) d = MAX_DISTANCE_CM;
        result.distanceCm = d;

        // 1. Fuzzification
        result.membership = fuzzify(d);

        // 2. Rule Evaluation (single-input rules: firing strength = antecedent membership)
        result.rules.rule1NearSlow    = result.membership.muNear;
        result.rules.rule2MedMedium   = result.membership.muMedium;
        result.rules.rule3FarFast     = result.membership.muFar;
        result.rules.safetyStopActive = (d <= STOP_DISTANCE_CM);

        // Mandatory safety stop for obstacles at or within 20 cm
        if (result.rules.safetyStopActive) {
            result.isStopped    = true;
            result.speedPercent = 0.0f;
            result.pwmValue     = 0;
            result.pca12Value   = 0;
            return result;
        }

        result.isStopped = false;

        // 3. Defuzzification (Weighted Average)
        float num = (result.rules.rule1NearSlow  * SPEED_SLOW) +
                    (result.rules.rule2MedMedium * SPEED_MEDIUM) +
                    (result.rules.rule3FarFast   * SPEED_FAST);
        float den = result.rules.rule1NearSlow +
                    result.rules.rule2MedMedium +
                    result.rules.rule3FarFast;

        float speed = (den > 0.0001f) ? (num / den) : 0.0f;
        if (speed < 0.0f) speed = 0.0f;
        if (speed > 100.0f) speed = 100.0f;

        result.speedPercent = speed;

        int pwm8 = roundHalfUp((speed / 100.0f) * 255.0f);
        if (pwm8 > 255) pwm8 = 255;
        if (pwm8 < 0) pwm8 = 0;

        result.pwmValue   = pwm8;
        result.pca12Value = mapPwm8ToPca12(pwm8);

        return result;
    }
};

#endif // FUZZY_LOGIC_CONTROLLER_H
