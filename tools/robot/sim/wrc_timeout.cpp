// Test harness for wrc_timeout.py; the script inserts the pinned method bodies.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>

using std::isfinite;
bool is_zero(float v) { return std::abs(v) < 1e-7f; }
bool is_positive(float v) { return v > 1e-7f; }
bool is_negative(float v) { return v < -1e-7f; }
float constrain_float(float v, float lo, float hi) { return std::clamp(v, lo, hi); }
namespace AP_HAL {
    uint32_t now = 1000;
    uint32_t millis() { return now; }
}

struct AC_PID {
    float _target, _error, _derivative, _target_derivative, _integrator;
    float _kp = 5, _ki = 30, _kd = .01f, _kff = 8, _kimax = 40;
    float _kpdmax = 0, _kdff = 0, _slew_limit_scale = 1;
    struct { bool _reset_filter, _I_set; } _flags;
    struct {
        float target, actual, error, P, I, D, FF, DFF, Dmod, slew_rate;
        bool reset, PD_limit, limit, I_term_set;
    } _pid_info;
    struct {
        float modifier(float, float) { return 1; }
        float get_slew_rate() { return 0; }
    } _slew_limiter;
    float get_filt_T_alpha(float) { return 1; }
    float get_filt_E_alpha(float) { return 1; }
    float get_filt_D_alpha(float) { return 1; }
    void reset_filter() { _flags._reset_filter = true; }
    void reset_I();
    float get_ff() const;
    void update_i(float, bool, float);
    float update_all(float, float, float, bool, float = 1, float = 1);
};

// TIMEOUT
struct AP_WheelRateControl {
    // TIMER
    AC_PID _rate_pid0, _rate_pid1;
    struct { bool lower, upper; } _limit[2];
    struct {
        float rate;
        float get_rate(uint8_t) { return rate; }
    } _wheel_encoder;
    bool enabled(uint8_t i) { return i < 2; }
    float get_rate_max_rads() { return 12; }
    float get_rate_controlled_throttle(uint8_t, float, float);
};
// METHODS

int main(int argc, char **argv) {
    assert(argc == 2);
    const bool split = std::string(argv[1]) == "split";
    // At 50 Hz feed both controllers a moving wheel, then zero demand
    // and a short coast. No timeouts and no model of the motor or the EKF.
    for (float ki : {30.f, 0.f}) {
        for (float demand : {20.f, 30.f}) {
            AP_WheelRateControl w{};
            w._rate_pid0._ki = w._rate_pid1._ki = ki;
            float out[2]{};
            auto step = [&](float pct, float speed) {
                AP_HAL::now += 20;
                w._wheel_encoder.rate = speed / .0425f;
                for (int i = 0; i < 2; ++i) {
                    out[i] = w.get_rate_controlled_throttle(i, pct, .02f);
                }
            };
            step(0, 0);
            for (int i = 0; i < 10; ++i) step(demand, 0);
            float stalled = out[0];
            for (int i = 0; i < 100; ++i) step(demand, .10f);
            float moving = out[0];
            for (int i = 10; i >= 0; --i) step(0, .01f*i);
            for (int i = 0; i < 75; ++i) step(0, 0);
            std::printf("%s I=%.0f demand=%.0f%% stalled=%.2f moving=%.2f Hold=%.2f/%.2f%%\n",
                        argv[1], ki, demand, stalled, moving, out[0], out[1]);
            assert(out[0] == out[1]);
            assert(ki == 0 ? out[0] == 0 : out[0] > 0);
        }
    }
    for (unsigned gap : {20u, 200u, 220u, 268000u}) {
        AP_WheelRateControl w{};
        float out[2]{};
        auto step = [&](float target_pct) {
            for (int i = 0; i < 2; ++i) {
                out[i] = w.get_rate_controlled_throttle(i, target_pct, .02f);
            }
        };
        step(0);
        assert(out[0] == 0 && out[1] == 0);
        // 10 ticks at 20%, synthetic stationary encoders. I = 0.2 * 2.4 * 30.
        for (int i = 0; i < 10; ++i) {
            AP_HAL::now += 20;
            step(20);
        }
        AP_HAL::now += gap;
        step(0);
        // Inspect after the derivative transient, with zero rate and target.
        for (int i = 0; i < 50; ++i) {
            AP_HAL::now += 20;
            step(0);
        }
        std::printf("%s gap=%u ms, output (%%) left=%.2f right=%.2f\n",
                    argv[1], gap, out[0], out[1]);
        assert(std::abs(out[0] - (gap > 200 ? 0 : 14.4f)) < .001f);
        assert(std::abs(out[1] - (gap > 200 && split ? 0 : 14.4f)) < .001f);
    }
}
