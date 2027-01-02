#include "vehicle_sync.h"

#include <math.h>

namespace Gimbal {

Vehicle_Sync::Difference Vehicle_Sync::compare(Vehicle_Aid &vehicle, uint8_t age, bool inverted) const
{
    const Moment &then = past_[(newest_ + PAST - age * STRIDE) % PAST];
    vehicle.project(joint_trig(then.joint_rad), inverted);
    const Vector3 &g = vehicle.gravity();
    return {{g.x - then.gravity.x, g.y - then.gravity.y, g.z - then.gravity.z}, wrap_pi(vehicle.vehicle_yaw_rad() - then.yaw_rad)};
}

// At the right age the difference stays the same while the vehicle moves.
void Vehicle_Sync::judge(uint8_t age, const Difference &d)
{
    constexpr float MEAN = 0.05f, MEMORY = 0.02f, CLEARLY = 0.7f, NOISE = 2.0e-6f;
    Difference &mean = mean_[age];
    const Vector3 off = {d.gravity.x - mean.gravity.x, d.gravity.y - mean.gravity.y, d.gravity.z - mean.gravity.z};
    const float yaw = wrap_pi(d.yaw_rad - mean.yaw_rad);
    mean.gravity.x += MEAN * off.x;
    mean.gravity.y += MEAN * off.y;
    mean.gravity.z += MEAN * off.z;
    mean.yaw_rad = wrap_pi(mean.yaw_rad + MEAN * yaw);
    spread_[age] += MEMORY * (off.x * off.x + off.y * off.y + off.z * off.z + yaw * yaw - spread_[age]);
    if (spread_[age] + NOISE < CLEARLY * spread_[best_]) {
        best_ = age;
    }
}

void Vehicle_Sync::step(Vehicle_Aid &vehicle, const Euler &camera, const float joint_rad[AXIS_COUNT])
{
    const float cr = cosf(camera.roll_rad);
    const Vector3 gravity = {-sinf(camera.roll_rad), sinf(camera.pitch_rad) * cr, cosf(camera.pitch_rad) * cr};
    if (++ms_ >= 10 || filled_ == 0) {
        ms_ = 0;
        newest_ = static_cast<uint8_t>((newest_ + 1U) % PAST);
        past_[newest_] = {{joint_rad[0], joint_rad[1], joint_rad[2]}, gravity, camera.yaw_rad};
        filled_ = filled_ < PAST ? static_cast<uint8_t>(filled_ + 1U) : filled_;
    }
    // Blended in, since each message brings its own small error and a step would show in the picture.
    constexpr float BLEND = 0.01f;
    now_.gravity.x += BLEND * (target_.gravity.x - now_.gravity.x);
    now_.gravity.y += BLEND * (target_.gravity.y - now_.gravity.y);
    now_.gravity.z += BLEND * (target_.gravity.z - now_.gravity.z);
    now_.yaw_rad = wrap_pi(now_.yaw_rad + (compared_ ? BLEND : 1.0f) * wrap_pi(target_.yaw_rad - now_.yaw_rad));
    compared_ = compared_ || message_ != 0;
    const Vector3 sum = {gravity.x + now_.gravity.x, gravity.y + now_.gravity.y, gravity.z + now_.gravity.z};
    const float scale = 1.0f / fmaxf(norm(sum), 0.5f);
    vehicle.place({sum.x * scale, sum.y * scale, sum.z * scale}, wrap_pi(camera.yaw_rad + now_.yaw_rad));
}

void Vehicle_Sync::compare_next(Vehicle_Aid &vehicle, bool inverted)
{
    const bool arrived = filled_ == PAST && vehicle.messages() != message_;
    if (!arrived && next_age_ >= AGES) {
        return;
    }
    const Vector3 gravity = vehicle.gravity();
    const float yaw_rad = vehicle.vehicle_yaw_rad();
    if (arrived) {
        message_ = vehicle.messages();
        target_ = compare(vehicle, best_, inverted);
        next_age_ = 0;
    } else {
        judge(next_age_, compare(vehicle, next_age_, inverted));
        next_age_++;
    }
    vehicle.place(gravity, yaw_rad);
}

}  // namespace Gimbal
