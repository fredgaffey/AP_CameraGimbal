#include "store.h"

#include "../boards/siyi_a8/registers.h"

namespace Self_Update {

using namespace Siyi_A8;

namespace {

constexpr uint32_t SCB_CCR = 0xE000ED14, CCR_IGNORE_BUS_FAULTS = 1U << 8;
static_assert(WINDOW_END == SETTINGS_PAGE, "slots must end before the saved settings");
constexpr uint32_t RECORDS = PAGE / sizeof(Record), TOTAL = RECORDS * JOURNAL_PAGES;
constexpr uint32_t READS = 3;  // before a wrong value in flash is believed
uint32_t open_slots;  // the slot that may be written plus one, or zero

bool flash_busy()
{
    return (reg32(FLASH_STS) & FLASH_BUSY) != 0;
}

// Bounded: over 1 s at 8 MHz and 70 ms at 144 MHz, both longer than a page erase. No
// operation starts while flash is busy, so a stuck controller costs one wait.
void flash_wait()
{
    for (uint32_t i = 0; i < 0x100000 && flash_busy(); i++) {
    }
}

bool flash_allowed(uint32_t address, uint32_t length)
{
    const auto inside = [&](uint32_t base, uint32_t size) {
        return address >= base && length <= size && address - base <= size - length;
    };
    return inside(JOURNAL_BASE, JOURNAL_PAGES * PAGE) ||
           (open_slots != 0 && inside(slot_base(open_slots - 1), SLOT_SIZE));
}

void erase_page(uint32_t page)
{
    if (flash_busy()) {
        return;
    }
    reg32(FLASH_STS) = FLASH_FLAGS;
    reg32(FLASH_CTRL) = FLASH_PAGE_ERASE;
    reg32(FLASH_ADD) = page;
    reg32(FLASH_CTRL) = FLASH_PAGE_ERASE | FLASH_START;
    __asm volatile("dsb");
    flash_wait();
    reg32(FLASH_CTRL) = 0;
}

bool program_word(uint32_t address, uint32_t value)
{
    if (flash_busy()) {
        return false;
    }
    reg32(FLASH_STS) = FLASH_FLAGS;
    reg32(FLASH_CTRL) = FLASH_PROGRAM;
    reg32(address) = value;
    __asm volatile("dsb");
    flash_wait();
    reg32(FLASH_CTRL) = 0;
    return reg32(address) == value;
}

Record *record_at(uint32_t index)
{
    return reinterpret_cast<Record *>(JOURNAL_BASE) + index;
}

void copy_words(void *to, const void *from, size_t length)
{
    Quiet_Reads quiet;
    volatile uint32_t *out = static_cast<volatile uint32_t *>(to);
    const volatile uint32_t *in = static_cast<const volatile uint32_t *>(from);
    for (size_t i = 0; i < length / 4; i++) {
        out[i] = in[i];
    }
}

bool blank(const void *data, size_t length)
{
    Quiet_Reads quiet;
    const volatile uint32_t *words = static_cast<const volatile uint32_t *>(data);
    for (size_t i = 0; i < length / 4; i++) {
        if (words[i] != 0xFFFFFFFF) {
            return false;
        }
    }
    return true;
}

// Index of the newest valid record, or TOTAL.
uint32_t newest(Record &best)
{
    uint32_t found = TOTAL;
    for (uint32_t i = 0, reads = 0; i < TOTAL; i++) {
        Record record;
        copy_words(&record, record_at(i), sizeof(record));
        const State &s = record.state;
        if (record.magic == RECORD_MAGIC && record.inverse == ~record.sequence &&
            record.crc == crc32(&record, offsetof(Record, crc)) && s.active < SLOT_COUNT &&
            (s.candidate == NO_SLOT || s.candidate == 1 - s.active) &&
            (found == TOTAL || record.sequence > best.sequence)) {
            best = record;
            found = i;
        } else if (record.magic != 0xFFFFFFFF && record.sequence != 0 && reads < READS &&
                   (found == TOTAL || record.sequence > best.sequence)) {
            reads++;  // perhaps misread: ignoring the newest record would bring back an old state
            i--;
            continue;
        }
        reads = 0;
    }
    return found;
}

}  // namespace

Quiet_Reads::Quiet_Reads()
{
    __asm volatile("mrs %0, faultmask\n cpsid f" : "=r"(faultmask_));
    ccr_ = reg32(SCB_CCR);
    reg32(SCB_CCR) = ccr_ | CCR_IGNORE_BUS_FAULTS;
    __asm volatile("dsb\n isb");
}

Quiet_Reads::~Quiet_Reads()
{
    __asm volatile("dsb");
    reg32(SCB_CCR) = ccr_;
    __asm volatile("msr faultmask, %0\n isb" : : "r"(faultmask_));
}

void flash_open(uint8_t slot)
{
    open_slots = slot < SLOT_COUNT ? slot + 1U : 0;
}

bool flash_erase(uint32_t page)
{
    if (page % PAGE != 0 || !flash_allowed(page, PAGE)) {
        return false;
    }
    for (int tries = 0; tries < 2; tries++) {
        erase_page(page);
        if (blank(reinterpret_cast<const void *>(page), PAGE)) {
            return true;
        }
    }
    return false;
}

bool flash_write(uint32_t address, const void *data, size_t length)
{
    if (address % 4 != 0 || length % 4 != 0 || !flash_allowed(address, length)) {
        return false;
    }
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    for (size_t i = 0; i < length; i += 4) {
        Quiet_Reads quiet;  // released between words, so interrupts still run
        const uint32_t word = static_cast<uint32_t>(bytes[i]) | static_cast<uint32_t>(bytes[i + 1]) << 8 |
                              static_cast<uint32_t>(bytes[i + 2]) << 16 |
                              static_cast<uint32_t>(bytes[i + 3]) << 24;
        if (reg32(address + i) != 0xFFFFFFFF ||
            (word != 0xFFFFFFFF && !program_word(address + i, word))) {
            return false;
        }
    }
    return true;
}

bool journal_read(State &state)
{
    Record best;
    if (newest(best) == TOTAL) {
        return false;
    }
    state = best.state;
    return true;
}

bool journal_write(const State &state, uint32_t reserve, bool may_erase)
{
    Record record;
    const uint32_t last = newest(record);
    record.sequence = last == TOTAL ? 1 : record.sequence + 1;
    record.magic = RECORD_MAGIC;
    record.state = state;
    record.inverse = ~record.sequence;
    record.crc = crc32(&record, offsetof(Record, crc));

    // After the newest record in its page, and only then in the other page. The page with
    // the newest record is never erased.
    uint32_t index = last == TOTAL ? RECORDS : last + 1;
    const uint32_t home = last == TOTAL ? 1 : last / RECORDS;
    for (; index + reserve < (home + 1) * RECORDS; index++) {
        if (blank(record_at(index), sizeof(Record)) &&
            flash_write(reinterpret_cast<uint32_t>(record_at(index)), &record, sizeof(record))) {
            return true;
        }
    }
    const uint32_t other = 1 - home;
    if (!may_erase || !flash_erase(JOURNAL_BASE + other * PAGE)) {
        return false;
    }
    for (uint32_t tries = 0; tries < 4; tries++) {
        if (flash_write(reinterpret_cast<uint32_t>(record_at(other * RECORDS + tries)), &record,
                        sizeof(record))) {
            return true;
        }
    }
    return false;
}

bool slot_header(uint32_t slot, Slot_Header &header)
{
    for (uint32_t i = 0; i < READS; i++) {
        copy_words(&header, reinterpret_cast<const void *>(slot_base(slot)), sizeof(header));
        if (header_ok(header, slot)) {
            return true;
        }
    }
    return false;
}

bool slot_vectors_ok(uint32_t slot, uint32_t image_size)
{
    Quiet_Reads quiet;
    const uint32_t base = slot_image(slot);
    const uint32_t stack = reg32(base);
    if (stack % 8 != 0 || stack < STACK_LOW || stack > STACK_HIGH) {
        return false;
    }
    for (uint32_t i = 1; i < VECTOR_COUNT; i++) {
        const uint32_t vector = reg32(base + 4 * i);
        if ((vector & 1) == 0 || vector < base + IMAGE_MIN || vector >= base + image_size) {
            return false;
        }
    }
    // A slot image must not carry the marker that lets the loader install it at 0x08003800.
    return reg32(base + MARKER_OFFSET) == 0;
}

void hash_flash(Sha256 &sha, uint32_t address, uint32_t length)
{
    while (length != 0) {
        uint32_t part[16];
        const uint32_t count = length < sizeof(part) ? length : sizeof(part);
        copy_words(part, reinterpret_cast<const void *>(address), count);
        sha.update(part, count);
        address += count;
        length -= count;
    }
}

namespace {

bool image_ok(uint32_t slot, void (*progress)())
{
    Slot_Header header;
    if (!slot_header(slot, header) || !slot_vectors_ok(slot, header.image_size)) {
        return false;
    }
    Sha256 sha;
    sha.init();
    for (uint32_t done = 0; done < header.image_size; done += PAGE) {
        const uint32_t left = header.image_size - done;
        hash_flash(sha, slot_image(slot) + done, left < PAGE ? left : PAGE);
        progress();
    }
    uint8_t digest[32];
    sha.finish(digest);
    return same_bytes(digest, header.sha256, sizeof(digest));
}

}  // namespace

bool slot_valid(uint32_t slot, void (*progress)())
{
    for (uint32_t i = 0; i < READS; i++) {
        if (image_ok(slot, progress)) {
            return true;
        }
    }
    return false;
}

namespace {

uint32_t mark_at(uint32_t slot, uint32_t offset)
{
    uint32_t value;
    copy_words(&value, reinterpret_cast<const void *>(slot_base(slot) + offset), sizeof(value));
    return value;
}

void set_mark(uint32_t slot, uint32_t offset, uint32_t value)
{
    Quiet_Reads quiet;
    if (reg32(slot_base(slot) + offset) == 0xFFFFFFFF) {
        program_word(slot_base(slot) + offset, value);
    }
}

}  // namespace

uint32_t slot_confirmed(uint32_t slot)
{
    const uint32_t sequence = mark_at(slot, MARK_CONFIRMED);
    return mark_at(slot, MARK_CONFIRMED + 4) == ~sequence ? sequence : 0;
}

void slot_mark_confirmed(uint32_t slot)
{
    Record record;
    if (newest(record) != TOTAL) {
        set_mark(slot, MARK_CONFIRMED, record.sequence);
        set_mark(slot, MARK_CONFIRMED + 4, ~record.sequence);
    }
}

bool slot_failed(uint32_t slot)
{
    return mark_at(slot, MARK_FAILED) != 0xFFFFFFFF;
}

void slot_mark_failed(uint32_t slot)
{
    set_mark(slot, MARK_FAILED, 0x4C494146);
}

void factory_loader()
{
    __asm volatile("cpsid i");
    erase_page(STATE_PAGE);
    if (reg32(STATE_PAGE) == READY_WORD) {
        program_word(STATE_PAGE, 0);
    }
    if (reg32(STATE_PAGE) != READY_WORD) {
        handoff().cookie = 0;
        __asm volatile("dsb");
        reg32(SCB_AIRCR) = AIRCR_RESET;
        __asm volatile("dsb");
        for (;;) {  // reset is already requested
        }
    }
}

}  // namespace Self_Update
