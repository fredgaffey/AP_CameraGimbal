// Flash layout, slot header and UART5 frames shared by the first stage, the application,
// the camera sender and the tests. See docs/self-update.md.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Self_Update {

constexpr uint32_t PAGE = 2048;
constexpr uint32_t STAGE_BASE = 0x08003800, STAGE_SIZE = 4 * PAGE;
constexpr uint32_t JOURNAL_BASE = STAGE_BASE + STAGE_SIZE, JOURNAL_PAGES = 2;
constexpr uint32_t WINDOW_END = 0x0807C000;  // saved settings follow. store.cpp compares it with the board
constexpr uint32_t SLOTS_BASE = JOURNAL_BASE + JOURNAL_PAGES * PAGE, SLOT_COUNT = 2;
constexpr uint32_t SLOT_SIZE = (WINDOW_END - SLOTS_BASE) / PAGE / SLOT_COUNT * PAGE;
constexpr uint32_t slot_base(uint32_t slot) { return SLOTS_BASE + slot * SLOT_SIZE; }
constexpr uint32_t slot_image(uint32_t slot) { return slot_base(slot) + PAGE; }
constexpr uint32_t IMAGE_MAX = SLOT_SIZE - PAGE;
constexpr uint32_t VECTOR_COUNT = 128, MARKER_OFFSET = 0x200, IMAGE_MIN = 0x204;
constexpr uint32_t STACK_LOW = 0x20000400, STACK_HIGH = 0x200107F0;
static_assert(slot_base(1) == 0x08041000 && slot_base(SLOT_COUNT) + PAGE == WINDOW_END, "one page is left over");

constexpr uint32_t BUILD_ID = 8;

struct Slot_Header {
    uint32_t magic;
    uint32_t board;
    uint32_t link_address;
    uint32_t image_size;  // multiple of 4
    uint32_t stage_interface;
    uint8_t build[BUILD_ID];  // the same for both slots of one package
    char version[20];
    uint8_t sha256[32];
    uint8_t reserved[44];
    uint32_t crc;  // CRC-32 of everything above
};
static_assert(sizeof(Slot_Header) == 128, "");
constexpr uint32_t HEADER_MAGIC = 0x31544C53;  // "SLT1"
constexpr uint32_t BOARD_A8_V3 = 0x334D3841;   // "A8M3"
constexpr uint32_t STAGE_INTERFACE = 1;

// Words after the header in the slot's first page, each programmed once. They let the first
// stage choose well if both journal pages are lost.
constexpr uint32_t MARK_CONFIRMED = 128;  // offset of the journal sequence at confirmation, then ~sequence
constexpr uint32_t MARK_FAILED = 136;     // offset of a word that is not blank once a confirmed image failed

// Package file: this header, then for each slot a Slot_Header and its image.
struct Package_Header {
    uint32_t magic;
    uint32_t board;
    uint32_t slots;
    uint32_t crc;
};
constexpr uint32_t PACKAGE_MAGIC = 0x31504741;  // "AGP1"

// Frame: two sync bytes, type, sequence, length (16 bits), payload, CRC-32 from type to
// the end of the payload. Every number is little-endian. The camera sends one request at
// a time and the gimbal answers each valid one with the same sequence and a Status.
constexpr uint8_t SYNC_0 = 0xE7, SYNC_1 = 0x5C, REPLY = 0x80;
constexpr uint32_t BLOCK = 128, FRAME_HEAD = 6, PAYLOAD_MAX = 8 + BLOCK;
constexpr uint32_t FRAME_MAX = FRAME_HEAD + PAYLOAD_MAX + 4;
enum Request : uint8_t { QUERY = 1, BEGIN, DATA, FINISH, ACTIVATE, ABORT };

enum class Code : uint8_t {
    OK,
    BUSY,             // still checking, ask again
    NOT_READY,        // not confirmed or not healthy yet
    MOTORS_ACTIVE,
    BAD_REQUEST,
    BAD_HEADER,       // wrong board, link address, size or stage
    ALREADY_RUNNING,
    REJECTED_BEFORE,  // this build failed its trial here
    NO_SESSION,
    WRONG_OFFSET,     // next_offset names the block that is wanted
    INCOMPLETE,
    CHECK_FAILED,     // the image in flash did not pass
    FLASH_FAILED,
    LOW_SUPPLY,
};

enum class Result : uint8_t { NONE, CONFIRMED, TRIAL_FAILED, IMAGE_INVALID, FELL_BACK };

struct Status {
    uint8_t code;
    uint8_t slot;       // running slot. Send the image for the other one
    uint8_t trial;
    uint8_t healthy;
    uint32_t session;   // CRC of the accepted header, 0 when idle
    uint32_t next_offset;
    uint8_t build[BUILD_ID];     // running
    uint8_t rejected[BUILD_ID];  // last one rejected, or zero
    uint8_t result;              // last trial
    uint8_t stage_interface;
    uint8_t reserved[2];
    char version[20];
    uint32_t unit;               // CRC-32 of the processor's unique ID
};
static_assert(sizeof(Status) == 56, "");

inline uint32_t crc32(const void *data, size_t length, uint32_t crc = 0)
{
    const uint8_t *bytes = static_cast<const uint8_t *>(data);
    crc = ~crc;
    for (size_t i = 0; i < length; i++) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; bit++) {
            crc = crc >> 1 ^ (crc & 1 ? 0xEDB88320U : 0U);
        }
    }
    return ~crc;
}

inline bool same_bytes(const void *a, const void *b, size_t length)
{
    const uint8_t *x = static_cast<const uint8_t *>(a), *y = static_cast<const uint8_t *>(b);
    uint8_t difference = 0;
    for (size_t i = 0; i < length; i++) {
        difference |= x[i] ^ y[i];
    }
    return difference == 0;
}

// Header fields that do not need the image.
inline bool header_ok(const Slot_Header &h, uint32_t slot)
{
    return h.magic == HEADER_MAGIC && h.board == BOARD_A8_V3 && h.link_address == slot_image(slot) &&
           h.stage_interface == STAGE_INTERFACE && h.image_size >= IMAGE_MIN &&
           h.image_size <= IMAGE_MAX && h.image_size % 4 == 0 &&
           h.crc == crc32(&h, offsetof(Slot_Header, crc));
}

}  // namespace Self_Update
