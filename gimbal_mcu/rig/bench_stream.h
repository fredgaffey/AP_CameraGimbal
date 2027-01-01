// The telemetry stream that tuning needs. Portable, no board code: the simulation sends it, and
// docs/tuning-rig.md asks for it in the bench firmware. stream.py reads it.
//
// The control task calls add() every 250 us. Every fourth call finishes a record of 32 bytes, every
// twentieth fills a payload of 192 bytes: 200 frames and 40.8 kB a second with the pc link framing.
#pragma once

#include <stdint.h>
#include <string.h>

namespace Gimbal {

struct Bench_Record {
    int16_t gyro[3];    // raw sensor words, mean of 4 samples, so that vibration does not fold down
    int16_t accel[3];   // the newest sample
    uint16_t count[3];  // encoders, newest
    int16_t target[3];  // roll, pitch, yaw in 1e-4 rad
    int16_t demand_mv[3];  // mean of the 4 demands that were sent, with the added test signal
    int16_t added_mv;      // the test signal alone, mean of 4
};
static_assert(sizeof(Bench_Record) == 32, "record layout");

struct Bench_Header {
    uint8_t layout, records, state, stop;  // stop: Bench_Stop
    uint32_t tick;       // 4 kHz count at the end of the first record. Time comes from here only
    uint32_t faults;
    uint32_t gains_id;   // checksum of the gains in use, so that a run cannot be filed wrongly
    uint16_t supply_mv;
    int16_t temperature_raw;
    uint16_t current[3];  // largest since the last frame, per motor
    uint16_t control_us;  // latest end of the control task since the last frame
    uint16_t late, dropped;
};
static_assert(sizeof(Bench_Header) == 32, "header layout");

class Bench_Stream {
public:
    static constexpr int RECORDS = 5, AVERAGE = 4;
    struct Payload {
        Bench_Header header;
        Bench_Record record[RECORDS];
    };

    // True when payload() is complete. It stays valid for 1 ms, until the next record is stored.
    bool add(uint32_t tick, const int16_t gyro[3], const int16_t accel[3], const uint16_t count[3],
             const float target_rad[3], const float demand_v[3], float added_v)
    {
        for (int i = 0; i < 3; i++) {
            gyro_[i] += gyro[i];
            demand_[i] += demand_v[i];
        }
        added_ += added_v;
        if (++samples_ < AVERAGE) return false;
        Bench_Record &r = payload_.record[used_];
        for (int i = 0; i < 3; i++) {
            r.gyro[i] = static_cast<int16_t>(gyro_[i] / AVERAGE);
            r.demand_mv[i] = static_cast<int16_t>(demand_[i] * (1000.0f / AVERAGE));
            r.target[i] = static_cast<int16_t>(target_rad[i] * 10000.0f);
            gyro_[i] = 0;
            demand_[i] = 0.0f;
        }
        memcpy(r.accel, accel, sizeof r.accel);
        memcpy(r.count, count, sizeof r.count);
        r.added_mv = static_cast<int16_t>(added_ * (1000.0f / AVERAGE));
        added_ = 0.0f;
        samples_ = 0;
        if (used_ == 0) payload_.header.tick = tick;
        used_ = (used_ + 1) % RECORDS;
        return used_ == 0;
    }
    Payload &payload() { return payload_; }

private:
    Payload payload_{{1, RECORDS, 0, 0, 0, 0, 0, 0, 0, {}, 0, 0, 0}, {}};
    int32_t gyro_[3]{};
    float demand_[3]{}, added_{};
    int samples_{}, used_{};
};

}  // namespace Gimbal
