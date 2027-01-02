#pragma once
/*
 * The gimbal MCU's log: message 65 on the private camera link, and the same payload as the
 * answer to USB request 78. This is its one definition. The MCU, the camera app and
 * gimbal_mcu/tools/a8_log.py follow it. Everything is little endian.
 *
 * 65 LOG, Linux -> MCU, flags 09: apcam_gmcu_log_request. Sent once a second while STATUS is
 *    fresh. The MCU sends no log without it, and stops 3 s after the last one.
 * 65 LOG, MCU -> Linux, flags 08: apcam_gmcu_log_header, then count records of one kind.
 *    Sent only when nothing else waits for the link, in frames of at most 125 bytes.
 * 78 on USB: u8 kind (EVENT or FAST), u16 first sequence. Answers with the records from
 *    there on, or from the oldest one left. No records: count 0, and sequence is the next one.
 *
 * 73 on USB, for the tuning rig: u8 1 asks for the stream for one second. Until then the gimbal
 *    sends apcam_gmcu_bench by itself, 200 a second, from the same samples. It is the layout of
 *    rig/bench_stream.h. Steps in tick show lost samples, and dropped counts them.
 *
 * Events are kept until the camera names a later one in next_event, so a lost frame is sent
 * again. Lost samples are not. Gaps in the sequence numbers show both.
 */
#include <stddef.h>
#include <stdint.h>

#define APCAM_GMCU_LOG 0x65U
#define APCAM_GMCU_LOG_LAYOUT 1U
#define APCAM_GMCU_LOG_PAYLOAD 112U

enum apcam_gmcu_log_kind : uint8_t { APCAM_GMCU_LOG_EVENT, APCAM_GMCU_LOG_FAST, APCAM_GMCU_LOG_LOOP, APCAM_GMCU_LOG_SLOW };
enum apcam_gmcu_log_header_flag : uint8_t {
    APCAM_GMCU_LOG_BURST = 1,     // full rate around an event
    APCAM_GMCU_LOG_PREVIOUS = 2,  // from before the last reset. Its times belong to that run
};
enum apcam_gmcu_log_request_flag : uint8_t {
    APCAM_GMCU_LOG_SPEAKS = 1,  // the camera passes messages to an autopilot, so the MCU need not
    APCAM_GMCU_LOG_KNOWN = 2,   // next_event is valid
};

struct apcam_gmcu_log_request {
    uint8_t layout, flags;
    uint8_t fast_hz;  // 0 to 200. Event bursts are always sent at 1 kHz
    uint8_t loop_hz;  // 0 to 100
    uint16_t next_event, reserved;
};
struct apcam_gmcu_log_header {
    uint8_t layout, kind, count, flags;
    uint16_t sequence;  // of the first record. Kinds count separately
    uint16_t step;      // sequence distance of the records
    uint32_t time_us;   // of the first record, low 32 bits of the MCU clock
    uint32_t sent_us;   // now, to join the clocks
};
struct apcam_gmcu_log_fast {  // one a millisecond. The same as Bench_Record of the tuning rig
    int16_t gyro[3];          // raw, mean of 4 samples
    int16_t accel[3];         // raw, newest
    uint16_t count[3];        // encoders: roll, pitch, yaw
    int16_t target[3];        // joint angle, 1e-4 rad
    int16_t demand_mv[3];     // mean of 4
    int16_t added_mv;         // test signal, 0 outside tuning
};
struct apcam_gmcu_log_loop {  // roll, pitch, yaw
    float angle_error[3], angle_integral[3];           // rad, rad/s
    float rate_target[3], rate_error[3], rate_integral[3];  // rad/s, rad/s, V
    float demand_v[3];
};
struct apcam_gmcu_log_slow {
    uint8_t state, owner, stop_reason, stabiliser, mount, degraded_axes, limited_axes, health;
    uint8_t link_health[4];  // as in 6B/64
    uint32_t faults, sensor_faults, overruns, sensor_timeouts, sensor_rejected;
    uint32_t events_lost, burst_lost;  // overwritten before they were sent
    uint16_t supply_mv, current_raw[3];
    int16_t temperature_raw;
    uint16_t control_us, tick_late_cycles, main_gap_us;  // worst since start
    uint32_t camera_frames, external_frames, camera_errors, external_errors;
};
struct apcam_gmcu_log_event {
    uint32_t time_us;
    uint16_t sequence, check;
    uint8_t code, detail, axis;
    uint8_t start;  // counts resets since power-up
    uint32_t bits;
    float value[4];
};
static_assert(sizeof(apcam_gmcu_log_request) == 8 && sizeof(apcam_gmcu_log_header) == 16 &&
              sizeof(apcam_gmcu_log_fast) == 32 && sizeof(apcam_gmcu_log_loop) == 72 &&
              sizeof(apcam_gmcu_log_slow) == 72 && sizeof(apcam_gmcu_log_event) == 32, "log layout");

struct apcam_gmcu_bench {
    uint8_t layout, records, state, stop;  // stop and gains_id belong to bench runs, 0 until those exist
    uint32_t tick;                         // 4 kHz, of the first record
    uint32_t faults, gains_id;
    uint16_t supply_mv;
    int16_t temperature_raw;
    uint16_t current[3];                   // the largest of each three inputs, now
    uint16_t control_us;                   // worst since start
    uint16_t late, dropped;                // low 16 bits of the overruns, and samples lost
    apcam_gmcu_log_fast record[5];
};
static_assert(sizeof(apcam_gmcu_bench) == 192, "tuning rig layout");

// What each event carries is in the table of gimbal_mcu/docs/logging.md.
enum apcam_gmcu_event : uint8_t {
    APCAM_GMCU_EVENT_START = 1, APCAM_GMCU_EVENT_CRASH, APCAM_GMCU_EVENT_STATE, APCAM_GMCU_EVENT_FAULT,
    APCAM_GMCU_EVENT_FAULT_AXIS, APCAM_GMCU_EVENT_DEGRADED, APCAM_GMCU_EVENT_COMMAND, APCAM_GMCU_EVENT_REFUSED,
    APCAM_GMCU_EVENT_OWNER, APCAM_GMCU_EVENT_LATCHED, APCAM_GMCU_EVENT_HORIZON, APCAM_GMCU_EVENT_SENSOR,
    APCAM_GMCU_EVENT_TRIP, APCAM_GMCU_EVENT_SETTING, APCAM_GMCU_EVENT_HEALTH, APCAM_GMCU_EVENT_STABILISER,
};

// A torn or damaged record does not match its check.
static inline uint16_t apcam_gmcu_log_check(const void *data, size_t words, uint32_t seed)
{
    const uint32_t *p = (const uint32_t *)data;
    uint32_t sum = seed ^ 0x9E3779B9U;
    for (size_t i = 0; i < words; i++) sum = ((sum << 5) | (sum >> 27)) + p[i];
    return (uint16_t)(sum ^ sum >> 16);
}
static inline uint16_t apcam_gmcu_event_check(apcam_gmcu_log_event event)
{
    event.check = 0;
    return apcam_gmcu_log_check(&event, sizeof(event) / 4, 0);
}

// Plain words for the pilot, at most 50 characters with the end. Returns the MAVLink severity,
// or -1 for an event that belongs in the log alone.
static inline int apcam_gmcu_event_text(const apcam_gmcu_log_event &event, char out[50])
{
    static const char *const AXIS[] = {"roll", "pitch", "yaw"};
    // In the order of Gimbal::Fault
    static const char *const FAULT[] = {
        "settings not valid", "clock error", "clock error", "computer too slow", "sensor time error",
        "sensor time error", "sensor data too old", "sensor not working", "sensor data not valid",
        "joint beyond its range", "turning too fast", "motor driver fault", "control error",
        "motor turns the wrong way", "motor stalled", "cannot reach its target", "angle and speed disagree",
        "motor overloaded", "calibration lost"};
    // In the order of Gimbal::Command_Result, from NOT_ACTIVE
    static const char *const REFUSAL[] = {
        "motors are off", "unknown sender", "clock error", "came too late", "came too late", "clock error",
        "another sender has control", "mode not supported", "mode not supported", "axis not supported",
        "target not valid", "horizon not known yet", "no heading from the vehicle"};
    const char *part[3] = {"", "", ""};
    int severity = 6;
    switch (event.code) {
    case APCAM_GMCU_EVENT_START: part[0] = "started"; break;
    case APCAM_GMCU_EVENT_CRASH:
        if (event.detail) return -1;  // where it happened
        severity = 3; part[0] = "restarted by itself after an error"; break;
    case APCAM_GMCU_EVENT_STATE:
        if (event.detail == 3) part[0] = "motors on";
        else if (event.detail != 4 && event.bits == 3) part[0] = "motors off";
        else return -1;
        break;
    case APCAM_GMCU_EVENT_FAULT:
        severity = 2;
        part[0] = "stopped, ";
        part[1] = event.detail < sizeof(FAULT) / sizeof(FAULT[0]) ? FAULT[event.detail] : "unknown fault";
        break;
    case APCAM_GMCU_EVENT_DEGRADED:
        if (event.axis > 2) return -1;
        severity = event.detail ? 4 : 6;
        part[0] = AXIS[event.axis];
        part[1] = event.detail == 1 ? " motor stalled, power reduced" :
                  event.detail ? " motor pushed away, power reduced" : " motor moves freely again";
        break;
    case APCAM_GMCU_EVENT_REFUSED:
        severity = 5;
        part[0] = "refused, ";
        part[1] = event.detail >= 2 && event.detail < 2 + sizeof(REFUSAL) / sizeof(REFUSAL[0]) ?
                  REFUSAL[event.detail - 2] : "unknown reason";
        break;
    case APCAM_GMCU_EVENT_LATCHED: severity = 4; part[0] = "motors off until power is switched off"; break;
    case APCAM_GMCU_EVENT_HORIZON:
        severity = event.detail ? 4 : 6;
        part[0] = event.detail ? "horizon may be off" : "horizon is good again";
        break;
    case APCAM_GMCU_EVENT_SENSOR:
        if (!event.bits) return -1;
        severity = 3; part[0] = "sensor check failed"; break;
    case APCAM_GMCU_EVENT_TRIP:
        if (!event.bits) return -1;
        severity = 2; part[0] = "motor protection cut the power"; break;
    default: return -1;
    }
    size_t n = 0;
    for (const char *p = "Gimbal: "; *p; p++) out[n++] = *p;
    for (const char *text : part)
        for (; *text && n < 49; text++) out[n++] = *text;
    out[n] = '\0';
    return severity;
}

// Keeps messages from repeating: the same one at most every 10 s, and 5 in a row at most.
struct apcam_gmcu_speaker {
    uint32_t key[8], said_ms[8], refill_ms;
    uint8_t next, used;

    bool allow(const apcam_gmcu_log_event &event, uint32_t now_ms)
    {
        const uint32_t wanted = 0x80000000U | (uint32_t)event.code << 16 | (uint32_t)event.detail << 8 | event.axis;
        for (unsigned i = 0; i < 8; i++)
            if (key[i] == wanted && now_ms - said_ms[i] < 10000U) return false;
        const uint32_t gained = (now_ms - refill_ms) / 1000U;
        if (gained) {
            used = gained < used ? (uint8_t)(used - gained) : 0;
            refill_ms = now_ms;
        }
        if (used >= 5 && event.code != APCAM_GMCU_EVENT_FAULT) return false;
        used = used < 255 ? used + 1 : used;
        key[next] = wanted;
        said_ms[next] = now_ms;
        next = (uint8_t)((next + 1) % 8);
        return true;
    }
};
