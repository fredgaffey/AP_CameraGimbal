// Flash access, the journal and slot checks. Linked into the first stage and into slot
// builds of the application.
#pragma once

#include "format.h"
#include "sha256.h"

namespace Self_Update {

constexpr uint8_t NO_SLOT = 0xFF;

// Complete update state. Every journal record holds all of it.
struct State {
    uint8_t active;       // confirmed slot
    uint8_t candidate;    // slot on trial, or NO_SLOT
    uint8_t previous_ok;  // the other slot holds an image that was confirmed before
    Result result;
    uint8_t starts;       // of the candidate
    uint8_t crashes;      // of the active image before it was healthy, in a row
    uint8_t unfinished;   // starts since it was last healthy
    uint8_t failures;     // all its crashes since it last ran for a long time
    uint8_t rejected[BUILD_ID];
};
static_assert(sizeof(State) == 16, "");

struct Record {
    uint32_t magic;
    uint32_t sequence;
    State state;
    uint32_t inverse;  // ~sequence
    uint32_t crc;
};
static_assert(sizeof(Record) == 32, "");
constexpr uint32_t RECORD_MAGIC = 0x314E524A;  // "JRN1"

// Passed from the stage to the image, above all RAM that startup code clears.
struct Handoff {
    uint32_t magic;
    uint32_t slot;
    uint32_t trial;
    uint32_t warm;      // RAM kept its contents across the reset
    uint32_t check;     // XOR of the words above
    uint32_t cookie, cookie_check;
    uint32_t uncounted;  // crashes that a worn journal could not record
};
constexpr uint32_t HANDOFF_ADDRESS = 0x200104C0, HANDOFF_MAGIC = 0x46464F48;
// Siyi_A8::Retained::ending. The stage is never replaced, so this address is fixed.
constexpr uint32_t RETAINED_ADDRESS = 0x20010400, ENDING_ADDRESS = RETAINED_ADDRESS + 8;
inline Handoff &handoff() { return *reinterpret_cast<Handoff *>(HANDOFF_ADDRESS); }
inline uint32_t handoff_check(const Handoff &h) { return h.magic ^ h.slot ^ h.trial ^ h.warm; }

// While one exists, a data bus fault from a half-written flash word is ignored and the
// load returns junk, which the CRC or SHA-256 then rejects. Interrupts are held off, so
// keep it well below the 250 us sensor tick.
class Quiet_Reads {
public:
    Quiet_Reads();
    ~Quiet_Reads();

private:
    uint32_t faultmask_, ccr_;
};

// Flash. Only the journal and the slot opened here can be changed. The stage opens none.
void flash_open(uint8_t slot);
bool flash_erase(uint32_t page);
bool flash_write(uint32_t address, const void *data, size_t length);  // whole words

bool journal_read(State &state);          // false if no record is valid
// Verified. Keeps `reserve` records free in the page, so that a later write needs no erase.
// Fails instead of erasing if may_erase is false: an erase stops the CPU for tens of ms.
bool journal_write(const State &state, uint32_t reserve, bool may_erase);

// Reads everything that decides whether a slot may run. progress() runs between parts.
bool slot_header(uint32_t slot, Slot_Header &header);
bool slot_vectors_ok(uint32_t slot, uint32_t image_size);
void hash_flash(Sha256 &sha, uint32_t address, uint32_t length);  // whole words
bool slot_valid(uint32_t slot, void (*progress)());

// See MARK_CONFIRMED. The newer of two confirmed slots has the higher number, 0 is none.
uint32_t slot_confirmed(uint32_t slot);
void slot_mark_confirmed(uint32_t slot);
bool slot_failed(uint32_t slot);
void slot_mark_failed(uint32_t slot);

// Erases the ready word and resets into the factory loader. Returns only on flash failure.
void factory_loader();

}  // namespace Self_Update
