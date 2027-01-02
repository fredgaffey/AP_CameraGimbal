#include "motor_test.h"

#if SIYI_A8_MOTOR_TEST
#include <initializer_list>

#include "registers.h"
#include "retained.h"

namespace Siyi_A8 {
namespace Motor_Test {

namespace {

// Written by the sensor interrupt and, under mask_shared(), by request().
struct State {
    Stage stage;
    uint8_t operation, axis, over, low;  // the last two: bad supply and current scans in a row
    uint16_t id, asked_mv, sweep;
    uint32_t reasons, drive_trips, began, awake_since, heard, stops;
    uint16_t elapsed_ms, applied_mv, field, field_start;
    uint16_t count[ENCODER_COUNT], start[ENCODER_COUNT];
    uint16_t rest[CURRENT_COUNT], peak[CURRENT_COUNT], supply_rest;
    uint32_t sum[CURRENT_COUNT], supply_sum, scans;
    uint64_t scan_us;
    float supply_top;
};
State test;
struct {
    float low, high;  // counts from neutral
    float neutral;
    bool known;
} travel[ENCODER_COUNT];

uint32_t ms_since(uint32_t tick)
{
    return (tick_count() - tick) * clock_state.tick_us / 1000;
}

int32_t difference(uint16_t to, uint16_t from)
{
    return ((to - from + 6144) & 4095) - 2048;
}

int32_t size(int32_t value)
{
    return value < 0 ? -value : value;
}

void end(uint32_t reasons)
{
    test.reasons |= reasons;
    test.stage = Stage::ENDED;
    test.applied_mv = 0;
}

bool near_limit()
{
    const auto &t = travel[test.axis];
    const float at = static_cast<float>(difference(test.count[test.axis], static_cast<uint16_t>(t.neutral)));
    return at < t.low + LIMIT_MARGIN || at > t.high - LIMIT_MARGIN;
}

// Each complete scan of the converters once.
uint32_t judge_readings()
{
    const Adc_Frame &adc = adc_latest();
    if (adc.time_us == 0 || age_us(time_us(), adc.time_us) > READINGS_MAX_US) {
        return SENSOR;
    }
    if (adc.time_us == test.scan_us) {
        return 0;
    }
    test.scan_us = adc.time_us;
    const float volts = static_cast<float>(adc.supply_raw) * (3.3f / 4096.0f * 11.0f);
    test.supply_top = volts > test.supply_top ? volts : test.supply_top;
    if (test.stage == Stage::MEASURE) {
        for (uint8_t i = 0; i < CURRENT_COUNT; i++) {
            test.sum[i] += adc.current_raw[i];
        }
        test.supply_sum += adc.supply_raw;
        test.scans++;
        return 0;
    }
    bool over = false;
    for (uint8_t i = 0; i < CURRENT_COUNT; i++) {
        const int32_t off = size(adc.current_raw[i] - test.rest[i]);
        test.peak[i] = off > test.peak[i] ? static_cast<uint16_t>(off) : test.peak[i];
        over = over || off > CURRENT_CODES;
    }
    const bool low = adc.supply_raw < SUPPLY_LOW || adc.supply_raw > SUPPLY_HIGH ||
                     adc.supply_raw + SUPPLY_DIP < test.supply_rest;
    test.over = over ? static_cast<uint8_t>(test.over + 1) : uint8_t{0};
    test.low = low ? static_cast<uint8_t>(test.low + 1) : uint8_t{0};
    return (test.over >= 2 ? CURRENT : 0U) | (test.low >= 2 ? SUPPLY : 0U);  // one wrong scan is noise
}

uint32_t judge_movement()
{
    uint32_t reasons = 0;
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        const int32_t moved = size(difference(test.count[i], test.start[i]));
        const bool chosen = test.operation == NUDGE && i == test.axis;
        if (moved > (chosen ? test.sweep + BEYOND_SWEEP : STILL)) {
            reasons |= chosen ? MOVED_TOO_FAR : WRONG_AXIS;
        }
    }
    return reasons | (test.operation == NUDGE && near_limit() ? TRAVEL_LIMIT : 0U);
}

void rest_known()
{
    uint32_t reasons = test.scans < 5 ? SENSOR : 0U;
    const uint32_t scans = test.scans == 0 ? 1 : test.scans;
    for (uint8_t i = 0; i < CURRENT_COUNT; i++) {
        test.rest[i] = static_cast<uint16_t>(test.sum[i] / scans);
        reasons |= size(test.rest[i] - 2048) > REST_CODES ? REST_CURRENT : 0U;
    }
    test.supply_rest = static_cast<uint16_t>(test.supply_sum / scans);
    reasons |= test.supply_rest < SUPPLY_LOW || test.supply_rest > SUPPLY_HIGH ? SUPPLY : 0U;
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        test.start[i] = test.count[i];
    }
    if (test.operation == NUDGE) {
        reasons |= !travel[test.axis].known ? NOT_CALIBRATED : near_limit() ? TRAVEL_LIMIT : 0U;
    }
    test.stage = Stage::EQUAL;
    if (reasons != 0) {
        end(reasons);
    }
}

// Ramp up, turn out, hold, turn back, ramp down. A rotor that follows the field rests 256 counts below the
// count that commutate() is given, so the field starts where the rotor is, if the encoder's zero is right.
void move_field(Drive &drive, uint32_t ms)
{
    if (ms < SETTLE_MS) {
        test.field_start = static_cast<uint16_t>((test.count[test.axis] + 256) & 4095);
        test.field = test.field_start;
        return;
    }
    ms -= SETTLE_MS;
    constexpr uint32_t OUT = RAMP_MS, HOLD = OUT + TURN_MS, BACK = HOLD + HOLD_MS, DOWN = BACK + TURN_MS, OVER = DOWN + RAMP_MS;
    if (ms >= OVER) {
        end(COMPLETE);
        return;
    }
    const uint32_t part = ms < OUT ? 0 : ms < HOLD ? ms - OUT : ms < BACK ? TURN_MS : ms < DOWN ? DOWN - ms : 0;
    const uint32_t share = ms < OUT ? ms : ms < DOWN ? RAMP_MS : OVER - ms;
    test.field = static_cast<uint16_t>((test.field_start + test.sweep * part / TURN_MS) & 4095);
    const uint32_t asked = test.asked_mv < CEILING_MV ? test.asked_mv : CEILING_MV;
    test.applied_mv = static_cast<uint16_t>(asked * share / RAMP_MS);
    // commutate() assumes 9 V. At the highest supply seen in this test the motor gets what was asked, and never more.
    const float scale = test.supply_top > 9.0f ? 9.0f / test.supply_top : 1.0f;
    drive.demand_v = static_cast<float>(test.applied_mv) * 0.001f * scale;
    drive.axis = test.axis;
    drive.field = test.field;
}

}  // namespace

void init(const Calibration &calibration)
{
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        // Stock's angles in degrees, as in board_profile.cpp: yaw, roll, pitch
        constexpr float MOST[ENCODER_COUNT] = {135.0f, 23.7f, 25.0f}, LEAST[ENCODER_COUNT] = {-135.0f, -23.7f, -90.0f};
        const float zero = calibration.joint[i].zero_counts;
        travel[i] = {LEAST[i] * (4096.0f / 360.0f), MOST[i] * (4096.0f / 360.0f), zero,
                     calibration.joint[i].valid && zero >= 0.0f && zero < 4096.0f};
    }
}

Drive step(const Sensor_Frame &frame, const uint16_t (&count)[ENCODER_COUNT], uint32_t tripped, bool active)
{
    Drive drive{};
    for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
        test.count[i] = count[i];
    }
    if (test.stage == Stage::IDLE || test.stage == Stage::ENDED) {
        return drive;
    }
    const uint32_t ms = ms_since(test.began);
    test.elapsed_ms = static_cast<uint16_t>(ms);
    uint32_t reasons = judge_readings();
    for (bool valid : frame.encoder_valid) {
        reasons |= valid ? 0U : SENSOR;
    }
    reasons |= frame.imu_valid ? 0U : SENSOR;
    reasons |= ms_since(test.heard) > KEEP_ALIVE_MS ? LOST_HOST : 0U;
    reasons |= motor_bench_stops != test.stops ? USB_STOP : 0U;  // a DISARM on a serial link
    if (test.stage != Stage::MEASURE) {
        reasons |= judge_movement();
        if (tripped != 0) {
            reasons |= DRIVE;
            test.drive_trips = tripped;
        }
    }
    if (reasons != 0) {
        end(reasons);
        return drive;
    }
    if (test.stage == Stage::MEASURE) {
        if (ms < MEASURE_MS) {
            return drive;
        }
        rest_known();
    } else if (test.stage == Stage::EQUAL && ms >= MEASURE_MS + EQUAL_MS) {
        test.awake_since = tick_count();
        test.stage = Stage::AWAKE;
        if (!active) {
            end(DRIVE);
        }
    }
    if (test.stage == Stage::AWAKE) {
        const uint32_t awake = ms_since(test.awake_since);
        drive.awake = true;
        if (awake >= AWAKE_MAX_MS) {
            end(TIME_LIMIT);
        } else if (test.operation == NUDGE) {
            move_field(drive, awake);
        } else if (awake >= WAKE_MS) {
            end(COMPLETE);
        }
    }
    if (test.stage == Stage::ENDED) {
        return {};
    }
    drive.on = true;
    return drive;
}

uint8_t request(const uint8_t *payload, uint8_t length, uint8_t (&report)[100])
{
    const auto word = [&](uint8_t at) { return static_cast<uint16_t>(payload[at] | payload[at + 1] << 8); };
    uint8_t answer = DONE;
    const uint32_t mask = mask_shared();
    const bool running = test.stage != Stage::IDLE && test.stage != Stage::ENDED;
    if (length == 1 && payload[0] == STOP) {
        if (running) {
            end(USB_STOP);
            motor_off();  // now. The next update finds the same answer
        }
    } else if (length == 3 && payload[0] == KEEP_ALIVE) {
        if (word(1) == test.id) {
            test.heard = tick_count();
        }
    } else if (length == 6 && (payload[0] == WAKE || payload[0] == NUDGE)) {
        const uint8_t axis = payload[1];
        const uint16_t mv = word(2), sweep = word(4);
        const bool nudge = payload[0] == NUDGE;
        if (running) {
            answer = BUSY;
        } else if (nudge ? axis >= ENCODER_COUNT || mv == 0 || sweep == 0 || sweep > SWEEP_MAX : axis != 0 || mv != 0 || sweep != 0) {
            answer = BAD_REQUEST;
        } else if (mv > CEILING_MV) {
            answer = TOO_MUCH_VOLTAGE;
        } else if (!clock_state.crystal_ok || !board_healthy() || !usb_proof_recorded()) {
            answer = NOT_READY;  // the mark of a healthy start is written to flash before this
        } else {
            const uint16_t id = test.id;
            test = {};
            test.id = static_cast<uint16_t>(id + 1);
            test.operation = payload[0];
            test.axis = axis;
            test.asked_mv = mv;
            test.sweep = sweep;
            test.stops = motor_bench_stops;
            test.began = test.heard = tick_count();
            test.stage = Stage::MEASURE;
        }
    } else {
        answer = BAD_REQUEST;
    }
    const State now = test;
    const Adc_Frame adc = adc_latest();
    const int16_t temperature = sensors_latest().temperature_raw;
    unmask_shared(mask);

    uint8_t used = 0;
    const auto put = [&](uint32_t value, uint8_t bytes) {
        for (uint8_t i = 0; i < bytes && used < sizeof(report); i++) {
            report[used++] = static_cast<uint8_t>(value >> (8 * i));
        }
    };
    put(1, 1);  // layout version, as in a8_motor_test.py
    put(answer, 1);
    put(static_cast<uint32_t>(now.stage), 1);
    put(now.operation, 1);
    put(now.id, 2);
    put(now.axis, 1);
    put((reg32(GPIOA + GPIO_IN) >> 9 & 1) | (reg32(GPIOA + GPIO_HIGH) >> 4 & 0xF) << 4, 1);  // PA9: level and setup
    put(now.reasons, 4);
    put(now.drive_trips, 4);
    put(now.elapsed_ms, 2);
    put(static_cast<uint32_t>(time_us() / 1000), 4);
    for (uint16_t value : {now.asked_mv, now.applied_mv, adc.supply_raw, now.supply_rest,
                           static_cast<uint16_t>(temperature), now.field}) {
        put(value, 2);
    }
    for (const auto &list : {now.count, now.start}) {
        for (uint8_t i = 0; i < ENCODER_COUNT; i++) {
            put(list[i], 2);
        }
    }
    for (const auto &list : {adc.current_raw, now.rest, now.peak}) {
        for (uint8_t i = 0; i < CURRENT_COUNT; i++) {
            put(list[i], 2);
        }
    }
    return used;
}

}  // namespace Motor_Test
}  // namespace Siyi_A8
#endif
