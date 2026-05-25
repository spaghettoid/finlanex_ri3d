#pragma once

/**
 * pid.hpp — A clean, header-only PID controller
 *
 * Usage:
 *   PID pid(kp, ki, kd);
 *   pid.setLimits(-100.0, 100.0);   // optional output clamping
 *   double output = pid.update(setpoint, measurement, dt);
 */

class PID {
public:
    // Construct with gains. All default to zero.
    PID(double kp = 0.0, double ki = 0.0, double kd = 0.0)
        : kp_(kp), ki_(ki), kd_(kd)
        , integral_(0.0), prev_error_(0.0)
        , out_min_(-127), out_max_(127)
        , integral_min_(-1e9), integral_max_(1e9)
        , initialized_(false)
    {}

    // ── Configuration ────────────────────────────────────────────────────────

    void setGains(double kp, double ki, double kd) {
        kp_ = kp; ki_ = ki; kd_ = kd;
    }

    // Clamp the total output to [min, max].
    void setLimits(double min, double max) {
        out_min_ = min;
        out_max_ = max;
    }

    // Clamp the integral accumulator independently (anti-windup).
    void setIntegralLimits(double min, double max) {
        integral_min_ = min;
        integral_max_ = max;
    }

    // Reset internal state (integral and derivative memory).
    void reset() {
        integral_    = 0.0;
        prev_error_  = 0.0;
        initialized_ = false;
    }

    // ── Main update ──────────────────────────────────────────────────────────

    /**
     * Compute the next control output.
     *
     * @param setpoint    Desired value.
     * @param measurement Actual (measured) value.
     * @param dt          Time elapsed since last call, in seconds. Must be > 0.
     * @return            Control output, clamped to [out_min_, out_max_].
     */
    double update(double error, double dt) {
        if (dt <= 0.0) return 0.0;
 
        // Proportional
        const double p = kp_ * error;
 
        // Integral (with anti-windup clamping)
        integral_ += error * dt;
        integral_  = clamp(integral_, integral_min_, integral_max_);
        const double i = ki_ * integral_;
 
        // Derivative (on error; skip on first call to avoid a spike)
        double d = 0.0;
        if (initialized_) {
            d = kd_ * (error - prev_error_) / dt;
        }
        prev_error_  = error;
        initialized_ = true;
 
        return clamp(p + i + d, out_min_, out_max_);
    }


    // ── Accessors ────────────────────────────────────────────────────────────

    double kp()       const { return kp_; }
    double ki()       const { return ki_; }
    double kd()       const { return kd_; }
    double integral() const { return integral_; }

private:
    // Gains
    double kp_, ki_, kd_;

    // State
    double integral_;
    double prev_error_;
    bool   initialized_;

    // Limits
    double out_min_, out_max_;
    double integral_min_, integral_max_;

    static double clamp(double v, double lo, double hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }
};