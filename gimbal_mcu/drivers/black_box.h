// The last moments of the gimbal, in RAM that a reset leaves alone. Portable, no board code.
//
// Control adds one sample a millisecond and the events. Neither ever waits: a full ring
// overwrites its oldest record. After a trigger the samples run on for half a ring and then
// stand still until the reader has them, so a burst shows what led to the event. Readers
// may be interrupted by control at any point and check every record they copied.
#pragma once

#include "apcam/gimbal_mcu_log.h"

namespace Gimbal {

using Fast_Record = apcam_gmcu_log_fast;
using Log_Event = apcam_gmcu_log_event;

struct Fast_Slot {
    uint32_t time_us;
    uint16_t sequence, check;
    Fast_Record record;
};

class Black_Box {
public:
    static constexpr uint16_t SAMPLES = 256, EVENTS = 64, AFTER = 128;
    struct Memory {
        uint32_t magic, magic_check;
        uint16_t next_sample, next_event;
        uint8_t start, crashes, reserved[2];  // crashes: what the board had counted
        Fast_Slot sample[SAMPLES];
        Log_Event event[EVENTS];
    };

    // With warm, records that an earlier run left are kept and its samples stand still.
    void init(Memory &memory, bool warm);

    // Writers: control, or others that hold control back.
    void add(uint32_t now_us, const Fast_Record &record);
    void event(uint32_t now_us, uint8_t code, uint8_t detail, uint8_t axis, uint32_t bits, const float *value,
               uint8_t values);
    void trigger();

    // Readers. False if the record is gone, damaged or not written yet.
    bool sample(uint16_t sequence, Fast_Slot &out) const;
    bool newest(Fast_Slot &out) const;
    bool event(uint16_t sequence, Log_Event &out) const;
    uint16_t next_sample() const { return load(memory_->next_sample); }
    uint16_t next_event() const { return load(memory_->next_event); }
    uint16_t oldest_event(uint16_t from) const;  // from, or the oldest left if that is gone

    // A burst that stands still, from first up to next_sample().
    bool frozen() const { return load(frozen_); }
    bool previous() const { return previous_; }  // it is from before the reset
    void release();                              // the reader is done with it
    void hold_off(bool off) { no_freeze_ = off; }  // a reader takes every sample as it comes
    uint32_t missed() const { return missed_; }  // samples that a standing burst kept out

private:
    template <typename T> static T load(const T &value) { return *const_cast<const volatile T *>(&value); }

    Memory *memory_{};
    Fast_Slot latest_{};  // also written while the ring stands still
    uint32_t missed_{};
    uint16_t sequence_{};
    uint16_t left_{};     // samples until it stands still
    bool frozen_{}, previous_{}, no_freeze_{};
};

}  // namespace Gimbal
