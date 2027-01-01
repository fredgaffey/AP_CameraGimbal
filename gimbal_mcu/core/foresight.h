// Turns the camera with the vehicle, from the turn rate that the autopilot is about to fly.
//
// ArduPilot's multirotors send their yaw rate target in AUTOPILOT_STATE_FOR_GIMBAL_DEVICE. In its
// simulator the vehicle follows 0.2 s later. Other vehicles send zero, which says nothing. So the
// target only counts as far as the vehicle has lately done what its targets said. The rest comes from
// the turn rate measured here, by the gyro and the yaw encoder.
#pragma once

#include "kinematics.h"

namespace Gimbal {

struct Yaw_Intent {
    uint64_t time_us;  // when it arrived
    float rads;        // about the vehicle's up axis, left positive
    bool valid;
};

class Foresight {
public:
    void reset() { *this = Foresight{}; }
    // Returns how fast a following camera should turn.
    float step(uint64_t now_us, const Yaw_Intent &intent, float vehicle_rads, float dt_s);
    float rads() const { return out_; }
    float trust() const { return trust_; }  // 0 to 1

private:
    uint64_t last_us_{};
    float gap_s_{0.1f};
    float expected_{}, wrong_{}, still_{}, trust_{0.5f};
    float turning_{}, smooth_{}, out_{};
};

}  // namespace Gimbal
