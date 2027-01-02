#pragma once
// Linux half of apcam/gimbal_mcu_log.h: asks the gimbal MCU for its log, joins its clock to
// ours and turns records into log records. No threads and no blocking: the writer behind
// emit() has its own queue and drops records when the card is slow.
#include "apcam/gimbal_mcu_log.h"
#include "camera_app/binlog.h"
#include <string.h>

class ca_gimbal_mcu_log {
public:
    typedef int (*send_fn)(void *opaque, uint8_t command, const uint8_t *payload, size_t length);
    typedef void (*emit_fn)(uint8_t id, const void *data, size_t size);

    // Once the MCU restarts its numbers may begin again.
    void restarted() { known_ = clock_known_ = false; }

    void update(uint64_t now_us, bool fresh, bool logging, bool speaks, send_fn send, void *opaque)
    {
        if (!fresh || now_us - asked_us_ < 1000000U) return;
        asked_us_ = now_us;
        apcam_gmcu_log_request ask{};
        ask.layout = APCAM_GMCU_LOG_LAYOUT;
        ask.flags = (speaks ? APCAM_GMCU_LOG_SPEAKS : 0) | (known_ ? APCAM_GMCU_LOG_KNOWN : 0);
        ask.fast_hz = logging ? 100 : 0;
        ask.loop_hz = logging ? 25 : 0;
        ask.next_event = next_event_;
        (void)send(opaque, APCAM_GMCU_LOG, reinterpret_cast<const uint8_t *>(&ask), sizeof(ask));
    }

    void receive(const uint8_t *p, size_t length, uint64_t now_us, emit_fn emit)
    {
        static const size_t sizes[] = {sizeof(apcam_gmcu_log_event), sizeof(apcam_gmcu_log_fast),
                                       sizeof(apcam_gmcu_log_loop), sizeof(apcam_gmcu_log_slow)};
        apcam_gmcu_log_header head;
        if (length < sizeof(head)) return;
        memcpy(&head, p, sizeof(head));
        if (head.layout != APCAM_GMCU_LOG_LAYOUT || head.kind > APCAM_GMCU_LOG_SLOW || !head.count ||
            length != sizeof(head) + head.count * sizes[head.kind]) return;
        join_clocks(head.sent_us, now_us);
        for (unsigned i = 0; i < head.count; i++) {
            const uint8_t *record = p + sizeof(head) + i * sizes[head.kind];
            const uint32_t time = head.time_us + i * head.step * 1000U;
            switch (head.kind) {
            case APCAM_GMCU_LOG_EVENT: event(record, now_us, emit); break;
            case APCAM_GMCU_LOG_FAST: fast(record, head, time, emit); break;
            case APCAM_GMCU_LOG_LOOP: loop(record, time, emit); break;
            default: slow(record, time, emit); break;
            }
        }
    }
    uint32_t lost() const { return lost_; }
    // The next message for the pilot, oldest first.
    bool take_text(uint8_t &severity, char text[50])
    {
        if (!words_) return false;
        severity = severity_[0];
        memcpy(text, text_[0], 50);
        words_--;
        memmove(severity_, severity_ + 1, words_);
        memmove(text_, text_ + 1, words_ * sizeof(text_[0]));
        return true;
    }

private:
    // The smallest delay seen is the truest. It may grow by 100 us a second, for clocks that drift apart.
    void join_clocks(uint32_t sent_us, uint64_t now_us)
    {
        const uint32_t offset = (uint32_t)now_us - sent_us;
        if (clock_known_ && (int32_t)(offset - offset_) > 0) {
            const uint64_t grown = (now_us - joined_us_) / 10000U;
            const uint32_t late = offset - offset_;
            if (late > 1000000U) offset_ = offset;  // another clock
            else offset_ += grown < late ? (uint32_t)grown : late;
        } else offset_ = offset;
        clock_known_ = true;
        joined_us_ = now_us;
        now_us_ = now_us;
    }
    uint64_t ours(uint32_t mcu_us) const
    {
        return now_us_ + (int64_t)(int32_t)(mcu_us + offset_ - (uint32_t)now_us_);
    }
    void event(const uint8_t *p, uint64_t now_us, emit_fn emit)
    {
        apcam_gmcu_log_event e;
        memcpy(&e, p, sizeof(e));
        if (e.check != apcam_gmcu_event_check(e)) return;
        const uint32_t key = (uint32_t)e.sequence << 16 | e.check;
        for (uint32_t seen : seen_) if (seen == key) return;
        seen_[place_++ % (sizeof(seen_) / sizeof(seen_[0]))] = key;
        const uint16_t ahead = (uint16_t)(e.sequence - next_event_);
        if (known_ && ahead && ahead < 0x8000U) lost_ += ahead;
        known_ = true;
        next_event_ = (uint16_t)(e.sequence + 1);
        // Times of an earlier start belong to another clock
        const bool present = e.start == start_ || e.code == APCAM_GMCU_EVENT_START;
        if (e.code == APCAM_GMCU_EVENT_START) start_ = e.start;
        ca_log_gme r{};
        r.time_us = present ? ours(e.time_us) : now_us;
        r.mcu_us = e.time_us; r.start = e.start; r.code = e.code; r.detail = e.detail; r.axis = e.axis;
        r.bits = e.bits; r.lost = lost_;
        memcpy(r.value, e.value, sizeof(r.value));
        emit(CA_LOG_GME, &r, sizeof(r));
        char text[50];
        const int severity = apcam_gmcu_event_text(e, text);
        if (severity >= 0 && speaker_.allow(e, (uint32_t)(now_us / 1000U)) && words_ < 4) {
            severity_[words_] = (uint8_t)severity;
            memcpy(text_[words_++], text, sizeof(text));
        }
    }
    void fast(const uint8_t *p, const apcam_gmcu_log_header &head, uint32_t time, emit_fn emit)
    {
        apcam_gmcu_log_fast f;
        memcpy(&f, p, sizeof(f));
        const uint64_t at = head.flags & APCAM_GMCU_LOG_PREVIOUS ? now_us_ : ours(time);
        ca_log_gmf r{};
        ca_log_gmt t{};
        r.time_us = t.time_us = at; r.mcu_us = t.mcu_us = time; r.flags = t.flags = head.flags;
        t.added = f.added_mv * 0.001f;
        for (unsigned i = 0; i < 3; i++) {
            r.gyro[i] = f.gyro[i] / 65.536f;
            r.accel[i] = f.accel[i] * (9.80665f / 4096.0f);
            t.encoder[i] = f.count[i] * (360.0f / 4096.0f);
            t.target[i] = f.target[i] * (1e-4f * 57.29578f);
            t.demand[i] = f.demand_mv[i] * 0.001f;
        }
        emit(CA_LOG_GMF, &r, sizeof(r));
        emit(CA_LOG_GMT, &t, sizeof(t));
    }
    void loop(const uint8_t *p, uint32_t time, emit_fn emit)
    {
        apcam_gmcu_log_loop l;
        memcpy(&l, p, sizeof(l));
        for (uint8_t i = 0; i < 3; i++) {
            const float deg = 57.29578f;
            ca_log_gml r = {ours(time), i, l.angle_error[i] * deg, l.angle_integral[i] * deg, l.rate_target[i] * deg,
                            l.rate_error[i] * deg, l.rate_integral[i], l.demand_v[i]};
            emit(CA_LOG_GML, &r, sizeof(r));
        }
    }
    void slow(const uint8_t *p, uint32_t time, emit_fn emit)
    {
        apcam_gmcu_log_slow s;
        memcpy(&s, p, sizeof(s));
        ca_log_gms r{};
        r.time_us = ours(time); r.state = s.state; r.owner = s.owner; r.stop = s.stop_reason; r.stabiliser = s.stabiliser;
        r.degraded = s.degraded_axes; r.health = s.health; r.faults = s.faults; r.sensor_faults = s.sensor_faults;
        r.supply = s.supply_mv * 0.001f; r.temperature = s.temperature_raw / 132.48f + 25.0f;
        for (unsigned i = 0; i < 3; i++) r.current[i] = s.current_raw[i];
        emit(CA_LOG_GMS, &r, sizeof(r));
        ca_log_gmx x = {r.time_us, s.overruns, s.sensor_timeouts, s.sensor_rejected, s.control_us, s.tick_late_cycles,
                        s.main_gap_us, s.camera_frames, s.external_frames, s.camera_errors, s.external_errors, s.events_lost + lost_};
        emit(CA_LOG_GMX, &x, sizeof(x));
    }

    uint64_t asked_us_ = 0, joined_us_ = 0, now_us_ = 0;
    uint32_t offset_ = 0, lost_ = 0, seen_[64] = {}, place_ = 0;
    uint16_t next_event_ = 0;
    uint8_t start_ = 0, words_ = 0, severity_[4] = {};
    char text_[4][50] = {};
    bool known_ = false, clock_known_ = false;
    apcam_gmcu_speaker speaker_{};
};
