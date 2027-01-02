// Compares a vehicle attitude with what the gimbal measured when that attitude was true.
//
// A message is 20 to 200 ms old when it arrives. Joined to the joint angles of now it gives a wrong
// horizon and heading whenever the vehicle moves. This keeps 0.3 s of the gimbal's own past, finds the
// age at which the two agree best, and carries the difference found then to the present by the gyro.
#pragma once

#include "vehicle_aid.h"

namespace Gimbal {

class Vehicle_Sync {
public:
    void reset() { *this = Vehicle_Sync{}; }
    // Once per millisecond, before the estimator uses vehicle.gravity() and the yaw filter.
    void step(Vehicle_Aid &vehicle, const Euler &camera, const float joint_rad[AXIS_COUNT]);
    // Once per millisecond in another tick: a new message, or one more possible age of the last one.
    void compare_next(Vehicle_Aid &vehicle, bool inverted);
    float late_s() const { return static_cast<float>(best_) * 0.01f * static_cast<float>(STRIDE); }

private:
    static constexpr uint8_t PAST = 32, AGES = 12, STRIDE = 2;  // every 10 ms, ages every 20 ms
    struct Moment {
        float joint_rad[AXIS_COUNT];
        Vector3 gravity;
        float yaw_rad;
    };
    struct Difference {
        Vector3 gravity;
        float yaw_rad;
    };
    Difference compare(Vehicle_Aid &vehicle, uint8_t age, bool inverted) const;
    void judge(uint8_t age, const Difference &d);

    Moment past_[PAST]{};
    Difference mean_[AGES]{};
    float spread_[AGES]{};
    Difference target_{}, now_{};
    bool compared_{};
    uint32_t message_{};
    uint8_t newest_{}, filled_{}, ms_{}, next_age_{AGES}, best_{2};
};

}  // namespace Gimbal
