// Target motion with limited speed, acceleration and jerk, and the speed to feed forward.
#pragma once

#include "kinematics.h"

namespace Gimbal {

// Moves one target angle. It never passes a goal that stands still.
class Smooth_Target {
public:
    void reset() { speed_ = accel_ = 0.0f; }
    // Advance target towards a goal that itself moves at goal_rads.
    float to_goal(float target, float goal, float goal_rads, float rate_max_rads, float dt_s);
    // Advance target at a commanded rate, stopping smoothly at low and high.
    float at_rate(float target, float rads, float low, float high, float dt_s);
    float speed_rads() const { return speed_; }

private:
    void change(float wanted_rads, float wanted_radss, float dt_s);
    float speed_{}, accel_{};
};

// Joins separate goal commands into a moving goal, so that a tracker sending 10 to 50 angles a
// second gives one smooth motion. A single command, or one after a pause, is a goal at rest.
class Goal_Stream {
public:
    void reset() { *this = Goal_Stream{}; }
    void command(float goal, uint64_t now_us);
    // The goal now. Carried on for at most one and a half of the usual gaps between commands.
    float goal(uint64_t now_us) const { return goal_ + speed_ * ahead_s(now_us); }
    float speed_rads(uint64_t now_us) const;

private:
    float ahead_s(uint64_t now_us) const;
    float goal_{}, speed_{}, gap_s_{};
    uint64_t last_us_{};
};

}  // namespace Gimbal
