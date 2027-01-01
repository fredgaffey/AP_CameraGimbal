#include "foresight.h"

#include <math.h>

namespace Gimbal {

float Foresight::step(uint64_t now_us, const Yaw_Intent &intent, float vehicle_rads, float dt_s)
{
    constexpr float RATE_MAX = 2.617994f;     // 150 deg/s, as fast as following may be
    constexpr float RESPONSE_PER_S = 6.0f;    // how the vehicle approaches its target
    constexpr float JUDGE_PER_S = 5.0f;       // memory of how well the target foretold the turn
    constexpr float CLEAR = 0.0027f;          // (3 deg/s)^2. Smaller turns prove nothing
    constexpr float WOBBLE_RADS = 0.13962634f;  // 8 deg/s. Slower turns are left to the pull towards the centre
    constexpr float SMOOTH_PER_S = 7.0f;

    if (intent.valid && intent.time_us > last_us_ && intent.time_us <= now_us) {
        const float gap = static_cast<float>(intent.time_us - last_us_) * 1.0e-6f;
        gap_s_ += 0.1f * (fminf(gap, 0.25f) - gap_s_);
        last_us_ = intent.time_us;
    }
    const bool fresh = last_us_ != 0 && static_cast<float>(now_us - last_us_) * 1.0e-6f < 2.0f * gap_s_ + 0.05f;
    const float target = fresh ? clamp(intent.rads, RATE_MAX) : 0.0f;

    // Did the vehicle do what was foretold, or would "it does not turn" have been closer?
    expected_ += RESPONSE_PER_S * dt_s * (target - expected_);
    const float miss = vehicle_rads - expected_;
    wrong_ += JUDGE_PER_S * dt_s * (miss * miss - wrong_);
    still_ += JUDGE_PER_S * dt_s * (vehicle_rads * vehicle_rads - still_);
    if (!fresh) {
        trust_ -= 2.0f * dt_s * (trust_ - fminf(trust_, 0.5f));
    } else if (wrong_ > 0.5f * still_ + CLEAR) {
        trust_ -= 8.0f * dt_s * trust_;
    } else if (wrong_ < 0.3f * still_ && still_ > CLEAR) {
        trust_ += 2.0f * dt_s * (1.0f - trust_);
    }

    turning_ += 15.0f * dt_s * (vehicle_rads - turning_);
    const float seen = turning_ - clamp(turning_, WOBBLE_RADS);
    const float wanted = clamp(fresh ? trust_ * target + (1.0f - trust_) * seen : seen, RATE_MAX);
    smooth_ += SMOOTH_PER_S * dt_s * (wanted - smooth_);
    out_ += SMOOTH_PER_S * dt_s * (smooth_ - out_);
    return out_;
}

}  // namespace Gimbal
