#include "smooth_target.h"

#include <math.h>

namespace Gimbal {

namespace {

constexpr float ACCEL_MAX = 4.363323f;  // 250 deg/s^2
constexpr float JERK_MAX = 52.35988f;   // 3000 deg/s^3
constexpr float BRAKE = 2.0f;           // rad/s^2, less than ACCEL_MAX so that the jerk limit has room
constexpr float NEAR_PER_S = 7.0f;      // speed per distance close to the goal

// The speed from which the target can still stop within this distance.
float stopping_speed(float distance)
{
    constexpr float LINEAR_RAD = BRAKE / (NEAR_PER_S * NEAR_PER_S);  // where both laws have the same slope
    const float d = fabsf(distance);
    const float speed = d < LINEAR_RAD ? NEAR_PER_S * d : sqrtf(BRAKE * (2.0f * d - LINEAR_RAD));
    return copysignf(speed, distance);
}

}  // namespace

void Smooth_Target::change(float wanted_rads, float wanted_radss, float dt_s)
{
    constexpr float QUICK_PER_S = 30.0f;
    // The most acceleration that the jerk limit can still take off before the speed is reached.
    const float left = wanted_rads - speed_, most = sqrtf(1.6f * JERK_MAX * fabsf(left));
    const float wanted = clamp(wanted_radss + clamp(QUICK_PER_S * left, most), ACCEL_MAX);
    accel_ += clamp(wanted - accel_, JERK_MAX * dt_s);
    speed_ += accel_ * dt_s;
}

float Smooth_Target::to_goal(float target, float goal, float goal_rads, float rate_max_rads, float dt_s)
{
    constexpr float REST_RAD = 2.0e-5f, REST_RADS = 2.0e-3f;
    const float left = goal - target;
    const float closing = stopping_speed(left), wanted = clamp(closing + goal_rads, rate_max_rads);
    // Slowing down begins with the braking itself, not with the error that a late start would leave.
    const float slope = fminf(NEAR_PER_S, BRAKE / fmaxf(fabsf(closing), 1.0e-3f));
    change(wanted, wanted == closing + goal_rads ? slope * (goal_rads - speed_) : 0.0f, dt_s);
    if (goal_rads == 0.0f && fabsf(left) < REST_RAD && fabsf(speed_) < REST_RADS) {
        reset();
        return goal;
    }
    return target + speed_ * dt_s;
}

float Smooth_Target::at_rate(float target, float rads, float low, float high, float dt_s)
{
    change(within(rads, fminf(stopping_speed(low - target), 0.0f), fmaxf(stopping_speed(high - target), 0.0f)), 0.0f, dt_s);
    return target + speed_ * dt_s;
}

void Goal_Stream::command(float goal, uint64_t now_us)
{
    constexpr float GAP_MAX_S = 0.25f, FILTER_ANGLE = 0.5f, FILTER_SPEED = 0.15f, JUMP_RAD = 0.1f, SPEED_MAX = 1.3089969f;
    const float gap = static_cast<float>(now_us - last_us_) * 1.0e-6f;
    const bool running = last_us_ != 0 && gap < GAP_MAX_S;
    const float expected = goal_ + speed_ * gap, miss = goal - expected;
    if (!running || fabsf(miss) > JUMP_RAD) {
        goal_ = goal;
        speed_ = 0.0f;
        gap_s_ = running ? gap : 0.0f;
    } else {
        gap_s_ += (gap_s_ > 0.0f ? 0.1f : 1.0f) * (gap - gap_s_);
        goal_ = expected + FILTER_ANGLE * miss;
        speed_ = clamp(speed_ + FILTER_SPEED * miss / fmaxf(gap_s_, 0.01f), SPEED_MAX);
        if (fabsf(goal - goal_) < 1.0e-4f && fabsf(speed_) < 2.0e-3f) {
            goal_ = goal;  // it stands still
            speed_ = 0.0f;
        }
    }
    last_us_ = now_us;
}

float Goal_Stream::ahead_s(uint64_t now_us) const
{
    return fminf(static_cast<float>(now_us - last_us_) * 1.0e-6f, 1.5f * gap_s_);
}

float Goal_Stream::speed_rads(uint64_t now_us) const
{
    return static_cast<float>(now_us - last_us_) * 1.0e-6f < 1.5f * gap_s_ ? speed_ : 0.0f;
}

}  // namespace Gimbal
