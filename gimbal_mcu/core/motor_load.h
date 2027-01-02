// The one rule for a voltage motor that works hard for long. A board gives the numbers in
// Profile::motor_load and must not add a rule of its own: a voltage profile with sustained_demand or
// sustained_us is refused.
//
// Slow: for each axis, sum = clamp(sum + (min(|V|, clip) - leak) * ms, 0, sum_max). A clock runs while any sum
// is above the threshold, and restarts at 0 once none is. Then the camera is sent to its neutral
// pose, and later the motors go off.
// Strong, if strong_us is set: time above strong_v counts up, and other time counts back down. At
// strong_us that axis gets reduced_v at most, until its sum is back at 0. Nothing is switched off.
#pragma once

#include "profile.h"

namespace Gimbal {

class Motor_Load {
public:
    void configure(const Motor_Load_Rules *rules, Timing_Rule timing)
    {
        *this = Motor_Load{};
        rules_ = rules;
        limits_ = !rules ? nullptr : timing == Timing_Rule::FLIGHT ? &rules->flight : &rules->bench;
    }
    void step(const float (&voltage_v)[AXIS_COUNT], uint32_t elapsed_us)
    {
        if (!rules_) {
            return;
        }
        bool above = false;
        for (uint8_t i = 0; i < AXIS_COUNT; i++) {
            Axis &axis = axis_[i];
            const float size = voltage_v[i] < 0.0f ? -voltage_v[i] : voltage_v[i];
            const float sum = axis.sum_vms + ((size < rules_->clip_v ? size : rules_->clip_v) - rules_->leak_v) *
                                                 static_cast<float>(elapsed_us) * 0.001f;
            axis.sum_vms = sum < 0.0f ? 0.0f : sum > limits_->sum_max_vms ? limits_->sum_max_vms : sum;
            above = above || axis.sum_vms > limits_->threshold_vms;
            if (limits_->strong_us) {
                axis.strong_us = size > rules_->strong_v       ? axis.strong_us + elapsed_us
                                 : axis.strong_us > elapsed_us ? axis.strong_us - elapsed_us
                                                               : 0U;
                axis.reduced = axis.reduced ? axis.sum_vms > 0.0f : axis.strong_us >= limits_->strong_us;
            }
        }
        const uint32_t before_us = above_us_;
        above_us_ = !above ? 0U : above_us_ < limits_->off_us ? above_us_ + elapsed_us : above_us_;
        recentre_ = before_us < limits_->recentre_us && above_us_ >= limits_->recentre_us;
    }
    bool recentre() const { return recentre_; }  // true once
    bool off() const { return limits_ && above_us_ >= limits_->off_us; }
    bool reduced(uint8_t axis) const { return axis_[axis].reduced; }
    float limit_v(uint8_t axis, float full_v) const
    {
        return reduced(axis) && rules_->reduced_v < full_v ? rules_->reduced_v : full_v;
    }
    float sum_vms(uint8_t axis) const { return axis_[axis].sum_vms; }
    uint32_t strong_us(uint8_t axis) const { return axis_[axis].strong_us; }

private:
    struct Axis {
        float sum_vms;
        uint32_t strong_us;
        bool reduced;
    };
    const Motor_Load_Rules *rules_{};
    const Motor_Load_Limits *limits_{};
    Axis axis_[AXIS_COUNT]{};
    uint32_t above_us_{};
    bool recentre_{};
};

}  // namespace Gimbal
