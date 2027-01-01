// C entry points for the tests.
#include "../../selfupdate/camera_sender.h"
#include "../../selfupdate/sha256.h"

#include <stdio.h>
#include <unistd.h>

// Set by a test: the card accepts the result file but keeps nothing of it.
extern "C" {
int test_card_loses_data;
int test_rename(const char *from, const char *to)
{
    if (test_card_loses_data != 0 && truncate(from, 0) != 0) {
        return -1;
    }
    return rename(from, to);
}
}

extern "C" int run_sender(const char *card, void *context,
                          size_t (*exchange)(void *, const uint8_t *, size_t, uint8_t *, size_t, uint32_t),
                          void (*wait)(void *, uint32_t), bool (*disarmed)(void *))
{
    return static_cast<int>(Self_Update::update_from_card(card, {context, exchange, wait, disarmed}));
}

extern "C" void sha256(const uint8_t *data, size_t length, uint8_t *digest)
{
    Self_Update::Sha256 sha;
    sha.init();
    sha.update(data, length / 3);
    sha.update(data + length / 3, length - length / 3);
    sha.finish(digest);
}
