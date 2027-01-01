// Limits for tuning runs on the bench. Portable, no board code: the simulation runs this file, and
// docs/tuning-rig.md asks for it in the bench firmware. The computer checks the same limits again.
//
// Once it trips it stays tripped until the next start(). The caller turns the motors off.
#pragma once

#include <math.h>
#include <stdint.h>

namespace Gimbal {

struct Bench_Limits {
    float volts;          // largest demand per motor. Demands are cut to this, not a reason to stop
    float supply_min_v, supply_max_v;
    float current;        // per motor, in the unit of the current reading, for 20 ms
    float rate_rads;      // camera turn rate, for 5 ms
    float temperature_c;  // the gimbal's own sensor. Motor windings have none
    float joint_min_rad[3], joint_max_rad[3];
    uint32_t run_ms;
    uint32_t silence_ms;  // since the computer last spoke
};

enum class Bench_Stop : uint8_t { NONE, SUPPLY, CURRENT, RATE, TEMPERATURE, JOINT, RUN_TIME, SILENCE, NOT_A_NUMBER };

struct Bench_Sample {
    float supply_v, temperature_c;
    float current[3], rate_rads[3], joint_rad[3];
};

class Bench_Guard {
public:
    void start(const Bench_Limits &limits) { *this = Bench_Guard{}; limits_ = limits; running_ = true; }
    void heard() { silent_ms_ = 0; }

    // Once per millisecond. True while the motors may run.
    bool step(const Bench_Sample &s)
    {
        if (!running_) return false;
        float total = s.supply_v + s.temperature_c;
        bool current = false, rate = false, joint = false;
        for (int i = 0; i < 3; i++) {
            total += s.current[i] + s.rate_rads[i] + s.joint_rad[i];
            current |= fabsf(s.current[i]) > limits_.current;
            rate |= fabsf(s.rate_rads[i]) > limits_.rate_rads;
            joint |= s.joint_rad[i] < limits_.joint_min_rad[i] || s.joint_rad[i] > limits_.joint_max_rad[i];
        }
        current_ms_ = current ? current_ms_ + 1 : 0;
        rate_ms_ = rate ? rate_ms_ + 1 : 0;
        if (!isfinite(total)) trip(Bench_Stop::NOT_A_NUMBER);
        if (s.supply_v < limits_.supply_min_v || s.supply_v > limits_.supply_max_v) trip(Bench_Stop::SUPPLY);
        if (current_ms_ >= 20) trip(Bench_Stop::CURRENT);
        if (rate_ms_ >= 5) trip(Bench_Stop::RATE);
        if (s.temperature_c > limits_.temperature_c) trip(Bench_Stop::TEMPERATURE);
        if (joint) trip(Bench_Stop::JOINT);
        if (++ran_ms_ > limits_.run_ms) trip(Bench_Stop::RUN_TIME);
        if (++silent_ms_ > limits_.silence_ms) trip(Bench_Stop::SILENCE);
        return running_;
    }
    Bench_Stop reason() const { return reason_; }

private:
    void trip(Bench_Stop why)
    {
        if (running_) reason_ = why;
        running_ = false;
    }
    Bench_Limits limits_{};
    uint32_t ran_ms_{}, silent_ms_{}, current_ms_{}, rate_ms_{};
    Bench_Stop reason_{Bench_Stop::NONE};
    bool running_{};
};

}  // namespace Gimbal
