// Camera side: installs a gimbal package from the microSD card over the UART5 link.
// Plain C++17 and POSIX files, so it can move into the camera application unchanged.
// It is not linked into any camera build yet. Run it once per camera start, in a thread.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Self_Update {

struct Link {
    void *context;
    // Sends one request and collects reply bytes until the timeout or until the buffer has
    // at least one complete reply. Returns the number of bytes, 0 for none.
    size_t (*exchange)(void *context, const uint8_t *data, size_t length, uint8_t *reply,
                       size_t capacity, uint32_t timeout_ms);
    void (*wait)(void *context, uint32_t ms);
    bool (*vehicle_disarmed)(void *context);  // must return false when it does not know
};

enum class Outcome : int {
    NOTHING_TO_DO,    // no manifest, or this package already has a final result
    INSTALLED,
    ROLLED_BACK,      // the gimbal returned to its previous image
    REJECTED,         // bad manifest or package, or refused by the gimbal
    INTERRUPTED,      // may be tried again at the next start
    NO_UPDATER,       // the gimbal did not answer, for example with stock firmware
    CARD_NOT_WRITABLE,
};

// Also answers a gimbal on trial when the card holds nothing, because a new image is
// confirmed only after it has heard from the camera.
Outcome update_from_card(const char *card_directory, const Link &link);

}  // namespace Self_Update
