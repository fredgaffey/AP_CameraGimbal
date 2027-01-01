// Fixed first stage. The factory loader starts it on every reset. It picks one checked
// image, counts the start in the journal and jumps. Updates never rewrite this code.
//
// It has no initialized or zeroed data, so nothing can depend on startup code.
#include "../boards/siyi_a8/registers.h"
#include "../boards/siyi_a8/retained.h"
#include "store.h"

using namespace Self_Update;
using namespace Siyi_A8;

extern "C" {
extern uint32_t _stage_stack_top;
void stage_reset();
void stage_fault();
__attribute__((used)) void stage_main();
}

namespace {

constexpr uint8_t TRIAL_STARTS = 3;
constexpr uint8_t FALLBACK_CRASHES = 3, FALLBACK_UNFINISHED = 8;
constexpr uint8_t LOADER_CRASHES = 8, LOADER_UNFINISHED = 16;
constexpr uint32_t COOKIE = 0x2C9E51A7;

using Vector = void (*)();
struct Vector_Table {
    uint32_t *stack;
    Vector entry[15];
};
#define F4 stage_fault, stage_fault, stage_fault, stage_fault
__attribute__((section(".vectors"), used)) const Vector_Table vectors = {
    &_stage_stack_top, {stage_reset, F4, F4, F4, stage_fault, stage_fault}};
__attribute__((section(".marker"), used)) const uint8_t marker[4] = {0x2E, 0x73, 0, 0};

void feed()
{
    reg32(IWDG_KEY) = 0xAAAA;  // the loader started it, about 5 s
}

void reject_candidate(State &s, Result result)
{
    Slot_Header header;
    if (slot_header(s.candidate, header)) {
        for (uint32_t i = 0; i < BUILD_ID; i++) {
            s.rejected[i] = header.build[i];
        }
    }
    s.candidate = NO_SLOT;
    s.starts = 0;
    s.previous_ok = 0;
    s.result = result;
}

[[noreturn]] void launch(uint32_t slot, bool trial, bool warm)
{
    Handoff &h = handoff();
    h.magic = HANDOFF_MAGIC;
    h.slot = slot;
    h.trial = trial;
    h.warm = warm;
    h.check = handoff_check(h);
    feed();
    const uint32_t base = slot_image(slot);
    reg32(SCB_VTOR) = base;
    __asm volatile(
        "dsb\n"
        "isb\n"
        "msr msp, %0\n"
        "bx %1\n"
        : : "r"(reg32(base)), "r"(reg32(base + 4)));
    __builtin_unreachable();
}

}  // namespace

extern "C" {

__attribute__((naked)) void stage_reset()
{
    __asm volatile(
        "cpsid i\n"
        "ldr r0, =_stage_stack_top\n"
        "mov sp, r0\n"
        "b stage_main\n"
        ".ltorg\n");
}

// The watchdog resets the unit.
void stage_fault()
{
    for (;;) {
    }
}

void stage_main()
{
    Handoff &h = handoff();
    const bool warm = h.cookie == COOKIE && h.cookie_check == ~COOKIE;
    // A crash needs evidence, since RAM also survives a short power dip. The loader clears
    // every cause bit after a watchdog reset and at no other time.
    const uint32_t causes = reg32(RCC_RESET_FLAGS) & RESET_CAUSES;
    const bool watchdog = causes == 0 || (causes & RESET_BY_WATCHDOG) != 0;
    const bool crashed = warm && (reg32(ENDING_ADDRESS) == ENDED_BY_FAULT || watchdog);
    reg32(ENDING_ADDRESS) = 0;
    h.cookie = COOKIE;
    h.cookie_check = ~COOKIE;
    feed();
    reg32(FLASH_KEY) = 0x45670123;  // once per reset, as stock does
    reg32(FLASH_KEY) = 0xCDEF89AB;
    flash_open(NO_SLOT);

    State s;
    if (!journal_read(s)) {
        s = State{};
        s.candidate = NO_SLOT;
        s.active = slot_valid(0, feed) ? 0 : 1;
    }

    if (s.candidate != NO_SLOT) {
        if (s.starts >= TRIAL_STARTS) {
            reject_candidate(s, Result::TRIAL_FAILED);
        } else if (!slot_valid(s.candidate, feed)) {
            reject_candidate(s, Result::IMAGE_INVALID);
        } else {
            s.starts++;
            if (journal_write(s)) {
                launch(s.candidate, true, warm);
            }
            s.starts--;  // not counted, so it must not run
        }
    }

    if (crashed && s.unfinished != 0 && s.crashes < LOADER_CRASHES) {
        s.crashes++;
    }
    const bool failing = s.crashes >= FALLBACK_CRASHES || s.unfinished >= FALLBACK_UNFINISHED;
    bool usable = slot_valid(s.active, feed);
    if ((failing || !usable) && s.previous_ok && slot_valid(1 - s.active, feed)) {
        s.candidate = s.active;
        reject_candidate(s, usable ? Result::FELL_BACK : Result::IMAGE_INVALID);
        s.active = 1 - s.active;
        s.crashes = 0;
        usable = true;
    }
    if (!usable || s.crashes >= LOADER_CRASHES || s.unfinished >= LOADER_UNFINISHED) {
        factory_loader();
    }
    if (usable) {
        s.unfinished++;
        journal_write(s);  // an uncounted start of a confirmed image is better than none
        launch(s.active, false, warm);
    }
    stage_fault();
}

}  // extern "C"
