// Application side: receives images over UART5, runs the trial and records its outcome.
// Main-loop context only.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Self_Update {

void update_poll(uint64_t now_us, const uint8_t *data, size_t length);
bool update_holds_motors();  // true on trial and during a transfer

}  // namespace Self_Update
