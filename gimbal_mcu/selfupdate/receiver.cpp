#include "receiver.h"

#include "../boards/siyi_a8/board.h"
#include "../boards/siyi_a8/boot_guard.h"
#include "../boards/siyi_a8/registers.h"
#include "../boards/siyi_a8/retained.h"
#include "store.h"

extern "C" const uint32_t _app_base[];

namespace Self_Update {

namespace {

constexpr uint64_t TRIAL_HEALTHY_US = 10000000;   // after the supervisor reports healthy
constexpr uint64_t TRIAL_TIMEOUT_US = 120000000;
constexpr uint64_t SESSION_TIMEOUT_US = 10000000;
constexpr uint64_t STABLE_US = 600000000;         // crashes before this count against the image
constexpr uint64_t HEALTHY_EARLIEST_US = 4000000;  // no start counts as healthy before this
constexpr uint64_t FRAME_GAP_US = 50000;          // ends a frame that stopped in the middle
constexpr uint64_t RESET_DELAY_US = 50000;        // lets the last reply leave

static_assert(sizeof(Siyi_A8::Retained) <= HANDOFF_ADDRESS - RETAINED_ADDRESS, "handoff overlaps");
static_assert(offsetof(Siyi_A8::Retained, ending) == ENDING_ADDRESS - RETAINED_ADDRESS, "the stage reads this");

constexpr uint32_t UNIQUE_ID = 0x1FFFF7F0;        // as the USB serial number

enum class Phase : uint8_t { IDLE, RECEIVING, CHECKING, READY };

Phase phase;
volatile bool hold = true;  // read by the sensor interrupt, which drives the motors only without it
bool healthy, updatable, stable;
uint64_t healthy_since, last_frame, last_byte, reset_at;
Slot_Header incoming;
uint32_t next_offset, checked, failed_session;
Sha256 sha;
uint8_t frame[FRAME_MAX];
size_t held;

uint8_t own_slot()
{
    return reinterpret_cast<uint32_t>(_app_base) == slot_image(0) ? 0 : 1;
}

uint8_t spare_slot()
{
    return 1 - own_slot();
}

// The stage says so. Without a valid handoff the journal decides, and doubt means a trial,
// which blocks updates and motors.
bool on_trial()
{
    const Handoff &h = handoff();
    if (h.magic == HANDOFF_MAGIC && h.check == handoff_check(h)) {
        return h.trial != 0;
    }
    State s;
    return !journal_read(s) || s.active != own_slot();
}
bool trial;

// Copies for the replies. Reading flash for every query would disturb the sensor timing.
State recorded;
Slot_Header own;

bool record_state(const State &s, bool may_erase = true)
{
    const bool written = journal_write(s, 0, may_erase);
    if (!journal_read(recorded)) {
        recorded = State{};
    }
    return written;
}

void stop_session()
{
    phase = Phase::IDLE;
    hold = trial;
    incoming.crc = 0;
    next_offset = 0;
    flash_open(NO_SLOT);
}

Code may_update(uint64_t now)
{
    if (trial || !healthy) {
        return Code::NOT_READY;
    }
    if (Siyi_A8::motor_active()) {
        return Code::MOTORS_ACTIVE;
    }
    // Stock treats 10 V or below as low. A dip during an erase is the likeliest power cut.
    const Siyi_A8::Adc_Frame &adc = Siyi_A8::adc_latest();
    const bool good = adc.time_us != 0 && now - adc.time_us < 200000 && adc.supply_v > 10.0f;
    return good ? Code::OK : Code::LOW_SUPPLY;
}

uint32_t word_at(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | static_cast<uint32_t>(p[1]) << 8 |
           static_cast<uint32_t>(p[2]) << 16 | static_cast<uint32_t>(p[3]) << 24;
}

Code begin(const uint8_t *payload, size_t length, uint64_t now)
{
    Slot_Header header;
    if (length != sizeof(header)) {
        return Code::BAD_REQUEST;
    }
    __builtin_memcpy(&header, payload, sizeof(header));
    if (!header_ok(header, spare_slot())) {
        return Code::BAD_HEADER;
    }
    if (same_bytes(own.build, header.build, BUILD_ID)) {
        updatable = updatable || healthy;  // the camera's probe of this path during a trial
        return Code::ALREADY_RUNNING;
    }
    const Code allowed = may_update(now);
    if (allowed != Code::OK) {
        return allowed;
    }
    if (phase != Phase::IDLE && same_bytes(&header, &incoming, sizeof(header))) {
        return Code::OK;  // repeated request, or a camera that restarted: carry on
    }
    State s;
    if (!journal_read(s)) {
        return Code::FLASH_FAILED;
    }
    if (same_bytes(s.rejected, header.build, BUILD_ID)) {
        return Code::REJECTED_BEFORE;
    }
    stop_session();
    // From here the motors cannot start. They may have started since the check above.
    hold = true;
    if (Siyi_A8::motor_active()) {
        hold = false;
        return Code::MOTORS_ACTIVE;
    }
    // The spare image stops counting as a fallback before any of it is erased.
    s.previous_ok = 0;
    s.candidate = NO_SLOT;
    s.starts = 0;
    s.result = Result::NONE;
    if (!record_state(s)) {
        hold = false;
        return Code::FLASH_FAILED;
    }
    flash_open(spare_slot());
    Siyi_A8::watchdog_feed();  // one erase takes up to half of the 0.1 s limit
    if (!flash_erase(slot_base(spare_slot()))) {
        stop_session();
        return Code::FLASH_FAILED;
    }
    incoming = header;
    phase = Phase::RECEIVING;
    return Code::OK;
}

Code store_block(const uint8_t *payload, size_t length)
{
    if (length < 8) {
        return Code::BAD_REQUEST;
    }
    if (phase != Phase::RECEIVING || word_at(payload) != incoming.crc) {
        return Code::NO_SESSION;
    }
    if (word_at(payload + 4) != next_offset) {
        return Code::WRONG_OFFSET;
    }
    const uint32_t left = incoming.image_size - next_offset;
    const uint32_t count = length - 8;
    if (left == 0 || count != (left < BLOCK ? left : BLOCK)) {
        return Code::BAD_REQUEST;
    }
    const uint32_t address = slot_image(spare_slot()) + next_offset;
    if (address % PAGE == 0) {
        Siyi_A8::watchdog_feed();
    }
    if ((address % PAGE == 0 && !flash_erase(address)) || !flash_write(address, payload + 8, count)) {
        stop_session();
        return Code::FLASH_FAILED;
    }
    next_offset += count;
    return Code::OK;
}

Code finish(const uint8_t *payload, size_t length)
{
    if (length != 4) {
        return Code::BAD_REQUEST;
    }
    if (phase == Phase::IDLE || word_at(payload) != incoming.crc) {
        return word_at(payload) == failed_session ? Code::CHECK_FAILED : Code::NO_SESSION;
    }
    if (phase == Phase::READY) {
        return Code::OK;
    }
    if (next_offset != incoming.image_size) {
        return Code::INCOMPLETE;
    }
    if (phase == Phase::RECEIVING) {
        sha.init();
        checked = 0;
        phase = Phase::CHECKING;
    }
    return Code::BUSY;
}

// One page per pass, so the main loop keeps its timing. Returns false if the image fails.
bool check_step()
{
    const uint32_t left = incoming.image_size - checked;
    const uint32_t count = left < PAGE ? left : PAGE;
    hash_flash(sha, slot_image(spare_slot()) + checked, count);
    checked += count;
    if (checked < incoming.image_size) {
        return true;
    }
    uint8_t digest[32];
    sha.finish(digest);
    if (!same_bytes(digest, incoming.sha256, sizeof(digest)) ||
        !slot_vectors_ok(spare_slot(), incoming.image_size) ||
        !flash_write(slot_base(spare_slot()), &incoming, sizeof(incoming))) {
        return false;
    }
    phase = Phase::READY;
    return true;
}

// Only this request makes the next start a trial. Until then any restart runs this image.
Code activate(uint64_t now)
{
    if (phase != Phase::READY) {
        return Code::NO_SESSION;
    }
    if (reset_at == 0) {
        State s;
        if (!journal_read(s)) {
            return Code::FLASH_FAILED;
        }
        s.candidate = spare_slot();
        s.starts = 0;
        if (!record_state(s)) {
            return Code::FLASH_FAILED;
        }
        reset_at = now + RESET_DELAY_US;
    }
    return Code::OK;
}

Code answer(uint8_t type, const uint8_t *payload, size_t length, uint64_t now)
{
    if (type == QUERY) {
        return Code::OK;
    }
    if (type == ABORT) {
        if (reset_at == 0) {
            stop_session();
        }
        return Code::OK;
    }
    if (type == BEGIN) {
        return begin(payload, length, now);
    }
    const Code allowed = may_update(now);
    if (allowed != Code::OK) {
        return allowed;
    }
    switch (type) {
    case DATA:
        return store_block(payload, length);
    case FINISH:
        return finish(payload, length);
    case ACTIVATE:
        return activate(now);
    default:
        return Code::BAD_REQUEST;
    }
}

void reply(uint8_t type, uint8_t sequence, Code code)
{
    uint8_t out[FRAME_HEAD + sizeof(Status) + 4] = {SYNC_0, SYNC_1, static_cast<uint8_t>(type | REPLY),
                                                    sequence, sizeof(Status), 0};
    Status status{};
    status.code = static_cast<uint8_t>(code);
    status.slot = own_slot();
    status.trial = trial;
    status.healthy = healthy;
    status.session = phase == Phase::IDLE ? 0 : incoming.crc;
    status.next_offset = next_offset;
    status.stage_interface = STAGE_INTERFACE;
    __builtin_memcpy(status.build, own.build, BUILD_ID);
    __builtin_memcpy(status.version, own.version, sizeof(status.version));
    __builtin_memcpy(status.rejected, recorded.rejected, BUILD_ID);
    status.result = static_cast<uint8_t>(recorded.result);
    const uint32_t unit[3] = {Siyi_A8::reg32(UNIQUE_ID), Siyi_A8::reg32(UNIQUE_ID + 4),
                              Siyi_A8::reg32(UNIQUE_ID + 8)};
    status.unit = crc32(unit, sizeof(unit));
    __builtin_memcpy(out + FRAME_HEAD, &status, sizeof(status));
    const uint32_t crc = crc32(out + 2, FRAME_HEAD - 2 + sizeof(status));
    __builtin_memcpy(out + FRAME_HEAD + sizeof(status), &crc, 4);
    Siyi_A8::uart_write(Siyi_A8::PORT_CAMERA, out, sizeof(out));
}

void drop(size_t count)
{
    held -= count;
    for (size_t i = 0; i < held; i++) {
        frame[i] = frame[i + count];
    }
}

// Takes every complete frame out of the buffer. Other traffic is skipped byte by byte.
void parse(uint64_t now)
{
    for (;;) {
        size_t skip = 0;
        while (skip < held && (frame[skip] != SYNC_0 || (skip + 1 < held && frame[skip + 1] != SYNC_1))) {
            skip++;
        }
        if (skip != 0) {
            drop(skip);
        }
        if (held < FRAME_HEAD) {
            return;
        }
        const size_t length = static_cast<size_t>(frame[4] | frame[5] << 8);
        if (length > PAYLOAD_MAX) {
            drop(1);
            continue;
        }
        const size_t total = FRAME_HEAD + length + 4;
        if (held < total) {
            return;
        }
        if (word_at(frame + FRAME_HEAD + length) != crc32(frame + 2, FRAME_HEAD - 2 + length)) {
            drop(1);
            continue;
        }
        last_frame = now;
        const uint8_t type = frame[2], sequence = frame[3];
        reply(type, sequence, answer(type, frame + FRAME_HEAD, length, now));
        drop(total);
    }
}

[[noreturn]] void restart()
{
    Siyi_A8::motor_off();
    Siyi_A8::heater_output_kill();
    __asm volatile("cpsid i\n dsb");
    Siyi_A8::reg32(Siyi_A8::SCB_AIRCR) = Siyi_A8::AIRCR_RESET;
    __asm volatile("dsb");
    for (;;) {  // reset is already requested
    }
}

void confirm()
{
    State s;
    if (!journal_read(s) || s.candidate != own_slot()) {
        return;
    }
    s.active = own_slot();
    s.candidate = NO_SLOT;
    s.previous_ok = 1;
    s.starts = s.crashes = s.unfinished = s.failures = 0;
    s.result = Result::CONFIRMED;
    if (!record_state(s)) {
        restart();  // trying again on every pass would wear the flash
    }
    slot_mark_confirmed(own_slot());
    trial = hold = false;
}

}  // namespace

bool update_holds_motors()
{
    return hold;
}

void update_poll(uint64_t now, const uint8_t *data, size_t length)
{
    static bool started;
    if (!started) {
        started = true;
        hold = trial = on_trial();
        if (!slot_header(own_slot(), own) || !journal_read(recorded)) {
            recorded = State{};  // replies stay empty. Updates read the journal again
        }
    }
    if (length != 0) {
        last_byte = now;
    } else if (held != 0 && now - last_byte > FRAME_GAP_US) {
        held = 0;  // the camera stopped inside a frame, so the next one starts afresh
    }
    while (length != 0) {
        const size_t room = sizeof(frame) - held;
        const size_t count = length < room ? length : room;
        __builtin_memcpy(frame + held, data, count);
        held += count;
        data += count;
        length -= count;
        parse(now);
    }
    if (phase == Phase::CHECKING && !check_step()) {
        failed_session = incoming.crc;
        stop_session();
    }
    if (phase != Phase::IDLE && reset_at == 0 && now - last_frame > SESSION_TIMEOUT_US) {
        stop_session();
    }
    if (trial) {
        if (healthy && updatable && now - healthy_since >= TRIAL_HEALTHY_US) {
            confirm();
        } else if (now >= TRIAL_TIMEOUT_US) {
            restart();
        }
    }
    // A long good run forgives earlier crashes. It tries once, and without an erase.
    if (!stable && !trial && healthy && now - healthy_since >= STABLE_US) {
        stable = true;
        State s;
        if (journal_read(s) && s.active == own_slot() && s.failures != 0) {
            s.failures = 0;
            record_state(s, false);
        }
    }
    if (update_holds_motors()) {
        Siyi_A8::motor_off();
    }
    if (reset_at != 0 && now >= reset_at) {
        restart();
    }
}

}  // namespace Self_Update

// Replaces boot_guard.cpp in slot builds. The first stage has already counted this start.
namespace Siyi_A8 {

extern "C" __attribute__((section(".guard"))) void boot_guard()
{
    using namespace Self_Update;
    reg32(SCB_VTOR) = reinterpret_cast<uint32_t>(_app_base);
    const Handoff &h = handoff();
    retained.warm_boot = h.magic == HANDOFF_MAGIC && h.check == handoff_check(h) && h.warm != 0;
    retained.guard_status = static_cast<uint32_t>(Guard_Status::RECORDED);
}

bool boot_guard_mark_healthy(bool erase_allowed)
{
    using namespace Self_Update;
    if (time_us() < HEALTHY_EARLIEST_US) {
        return false;  // too early to be true, and short power cycles must keep counting
    }
    handoff().uncounted = 0;
    healthy = true;
    healthy_since = time_us();
    State s;
    if (!journal_read(s) || s.active != own_slot() || s.unfinished == 0) {
        return true;
    }
    s.crashes = s.unfinished = 0;
    // The motors must not start during an erase. A write alone does not hold them.
    const bool before = hold;
    hold = true;
    const bool may_erase = erase_allowed && !motor_active();
    hold = before || may_erase;
    const bool written = journal_write(s, 0, may_erase);
    hold = before;
    return written;
}

// The first stage reaches the loader without USB help from this image, so a USB fault does
// not count against it.
bool boot_guard_usb_proven()
{
    return true;
}

Boot_Counts boot_guard_counts()
{
    Self_Update::State s{};
    Self_Update::journal_read(s);
    return {1, s.unfinished, s.crashes};
}

void enter_loader()
{
    Self_Update::factory_loader();
}

}  // namespace Siyi_A8
