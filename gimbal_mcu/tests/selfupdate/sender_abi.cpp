// C entry points for the tests.
#include "../../selfupdate/camera_sender.h"
#include "../../selfupdate/sha256.h"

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
