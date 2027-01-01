// SHA-256 (FIPS 180-4), sized for the first stage.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace Self_Update {

class Sha256 {
public:
    void init();
    void update(const void *data, size_t length);
    void finish(uint8_t digest[32]);

private:
    void block();
    uint32_t state_[8];
    uint32_t words_[16];
    uint32_t length_;  // bytes, enough below 512 MiB
};

}  // namespace Self_Update
