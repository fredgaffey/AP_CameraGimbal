// The first motor test: one motor, weak and brief, started over USB. Only in the image that is built
// with SIYI_A8_MOTOR_TEST=1. See docs/first-motor-test.md.
//
// This file decides when to stop and where the field points. It writes no timer and no pin: motor.cpp asks
// it before every update, keeps all its own trips, and remains the only writer of the motor outputs.
#pragma once

#include <stdint.h>

#include "board.h"

namespace Siyi_A8 {
namespace Motor_Test {

constexpr uint32_t CEILING_MV = 1000;        // amplitude of one phase against the star point
constexpr uint32_t MEASURE_MS = 300;         // everything off: what the readings are at rest
constexpr uint32_t EQUAL_MS = 50;            // nine equal phases, PA9 still low
constexpr uint32_t WAKE_MS = 1500;           // PA9 high, nine equal phases
constexpr uint32_t SETTLE_MS = 100, RAMP_MS = 200, TURN_MS = 600, HOLD_MS = 100;  // nudge, 1.8 s in all
constexpr uint32_t AWAKE_MAX_MS = 1950;
constexpr uint32_t KEEP_ALIVE_MS = 300;
constexpr uint16_t SWEEP_MAX = 128;          // encoder counts: 1/8 electrical turn is 11.25 degrees

// Ours. 64 counts are 5.6 degrees past the field, 34 are 3 degrees.
constexpr int32_t BEYOND_SWEEP = 64, STILL = 34;
constexpr float LIMIT_MARGIN = 34.0f;        // counts before a stock travel limit
// On stock's scale of probably 4000 mA per volt, 93 codes are 300 mA: an eighth of the 2500 mA at which
// stock reduces its voltage. The scale is unconfirmed, so this is 75 mV at the input in any case.
constexpr int32_t CURRENT_CODES = 93;
constexpr int32_t REST_CODES = 150;          // a resting input further than this from 1.65 V is not understood
// 3.3 V * 11 / 4096 per code
constexpr uint16_t SUPPLY_LOW = 1129, SUPPLY_HIGH = 1467, SUPPLY_DIP = 113;  // 10.0 V, 13.0 V, 1.0 V
constexpr uint64_t READINGS_MAX_US = 50000;

enum class Stage : uint8_t { IDLE, MEASURE, EQUAL, AWAKE, ENDED };
enum Operation : uint8_t { STOP = 0, WAKE = 1, NUDGE = 2, KEEP_ALIVE = 3 };
enum Answer : uint8_t { DONE, BUSY, BAD_REQUEST, TOO_MUCH_VOLTAGE, NOT_READY };
// Why a test ended
constexpr uint32_t COMPLETE = 1;
constexpr uint32_t USB_STOP = 2;
constexpr uint32_t LOST_HOST = 4;
constexpr uint32_t TIME_LIMIT = 8;
constexpr uint32_t WRONG_AXIS = 16;
constexpr uint32_t MOVED_TOO_FAR = 32;
constexpr uint32_t TRAVEL_LIMIT = 64;
constexpr uint32_t CURRENT = 128;
constexpr uint32_t SUPPLY = 256;
constexpr uint32_t SENSOR = 512;
constexpr uint32_t DRIVE = 1024;  // a trip of motor.cpp, in drive_trips
constexpr uint32_t REST_CURRENT = 2048;  // an input was not near 1.65 V before the start
constexpr uint32_t NOT_CALIBRATED = 4096;

struct Drive {  // what motor.cpp may do in this update
    bool on, awake;
    uint8_t axis;
    uint16_t field;  // takes the place of the encoder count
    float demand_v;  // on the 9 V scale of commutate()
};

void init(const Calibration &calibration);
// Sensor interrupt, before each update. count: the judged encoders. tripped: trips of the drive, or 0
Drive step(const Sensor_Frame &frame, const uint16_t (&count)[ENCODER_COUNT], uint32_t tripped, bool active);
// USB interrupt. Returns the length of the report.
uint8_t request(const uint8_t *payload, uint8_t length, uint8_t (&report)[100]);

}  // namespace Motor_Test
}  // namespace Siyi_A8
