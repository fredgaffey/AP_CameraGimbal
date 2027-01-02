#include "black_box.h"

#include <string.h>

namespace Gimbal {

namespace {

constexpr uint32_t MAGIC = 0x424F5831;  // changes with the layout

// Words of a slot without the one that holds sequence and check.
uint16_t slot_check(const Fast_Slot &slot)
{
    return apcam_gmcu_log_check(&slot.record, sizeof(slot.record) / 4, slot.time_us + slot.sequence);
}

// Keeps the compiler from moving the record behind its announcement.
inline void barrier()
{
    __asm volatile("" ::: "memory");
}

}  // namespace

void Black_Box::init(Memory &memory, bool warm)
{
    *this = {};
    memory_ = &memory;
    const bool kept = warm && memory.magic == MAGIC && memory.magic_check == ~MAGIC;
    if (!kept) {
        memset(&memory, 0, sizeof(memory));
        for (Fast_Slot &slot : memory.sample) {
            slot.check = static_cast<uint16_t>(~slot_check(slot));
        }
        for (Log_Event &event : memory.event) {
            event.check = static_cast<uint16_t>(~apcam_gmcu_event_check(event));
        }
        memory.magic = MAGIC;
        memory.magic_check = ~MAGIC;
        return;
    }
    memory.start++;
    Fast_Slot last;
    frozen_ = previous_ = sample(static_cast<uint16_t>(memory.next_sample - 1), last);
    sequence_ = memory.next_sample;
}

void Black_Box::add(uint32_t now_us, const Fast_Record &record)
{
    Fast_Slot slot;
    slot.time_us = now_us;
    slot.sequence = sequence_;
    slot.record = record;
    slot.check = slot_check(slot);
    latest_ = slot;
    sequence_++;
    if (frozen_) {
        missed_++;
        return;
    }
    memory_->sample[slot.sequence % SAMPLES] = slot;
    barrier();
    memory_->next_sample = sequence_;
    if (left_ != 0 && --left_ == 0) {
        frozen_ = !no_freeze_;
    }
}

void Black_Box::trigger()
{
    if (!frozen_ && left_ == 0) {
        left_ = AFTER;
    }
}

void Black_Box::release()
{
    // Samples went on counting, so the ring continues at the present number.
    previous_ = false;
    barrier();
    frozen_ = false;
}

void Black_Box::event(uint32_t now_us, uint8_t code, uint8_t detail, uint8_t axis, uint32_t bits, const float *value,
                      uint8_t values)
{
    Log_Event event{};
    event.time_us = now_us;
    event.sequence = memory_->next_event;
    event.code = code;
    event.detail = detail;
    event.axis = axis;
    event.start = memory_->start;
    event.bits = bits;
    for (uint8_t i = 0; i < values && i < 4; i++) {
        event.value[i] = value[i];
    }
    event.check = apcam_gmcu_event_check(event);
    memory_->event[event.sequence % EVENTS] = event;
    barrier();
    memory_->next_event = static_cast<uint16_t>(event.sequence + 1);
}

bool Black_Box::sample(uint16_t sequence, Fast_Slot &out) const
{
    out = memory_->sample[sequence % SAMPLES];
    barrier();
    return out.sequence == sequence && out.check == slot_check(out);
}

bool Black_Box::newest(Fast_Slot &out) const
{
    out = latest_;
    barrier();
    return out.check == slot_check(out) && (out.time_us != 0 || out.sequence != 0);
}

bool Black_Box::event(uint16_t sequence, Log_Event &out) const
{
    out = memory_->event[sequence % EVENTS];
    barrier();
    return out.sequence == sequence && out.check == apcam_gmcu_event_check(out);
}

uint16_t Black_Box::oldest_event(uint16_t from) const
{
    const uint16_t next = next_event();
    if (static_cast<uint16_t>(next - from) <= EVENTS) {
        return from;
    }
    from = static_cast<uint16_t>(next - EVENTS);
    Log_Event event_;
    while (from != next && !event(from, event_)) {  // after a power-up most of the ring is empty
        from++;
    }
    return from;
}

}  // namespace Gimbal
