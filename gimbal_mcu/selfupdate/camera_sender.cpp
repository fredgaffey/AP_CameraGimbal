#include "camera_sender.h"

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include <map>
#include <string>
#include <vector>

#include "format.h"
#include "sha256.h"

namespace Self_Update {

namespace {

constexpr char MANIFEST[] = "A8GIMBAL.TXT", RESULT[] = "A8GIMBAL_RESULT.TXT";
constexpr int ATTEMPTS = 3;           // for one package, counted on the card
constexpr int TRIES = 5;              // for one request
constexpr uint32_t REPLY_MS = 300;
constexpr uint32_t TRIAL_WAIT_S = 480;  // three trial starts of 120 s, and margin
constexpr size_t PACKAGE_MAX = sizeof(Package_Header) + SLOT_COUNT * (sizeof(Slot_Header) + IMAGE_MAX);

using Fields = std::map<std::string, std::string>;

bool read_file(const std::string &path, size_t limit, std::vector<uint8_t> &data)
{
    FILE *file = fopen(path.c_str(), "rb");
    if (file == nullptr) {
        return false;
    }
    data.resize(limit + 1);
    data.resize(fread(data.data(), 1, limit + 1, file));
    const bool ok = ferror(file) == 0 && data.size() <= limit;
    fclose(file);
    return ok;
}

// Lines of key=value. Anything else, or a repeated key, fails.
bool read_fields(const std::string &path, Fields &fields)
{
    std::vector<uint8_t> data;
    if (!read_file(path, 2048, data)) {
        return false;
    }
    std::string line;
    data.push_back('\n');
    for (const uint8_t byte : data) {
        if (byte == '\r') {
            continue;
        }
        if (byte != '\n') {
            line += static_cast<char>(byte);
            continue;
        }
        const size_t equals = line.find('=');
        if (!line.empty() &&
            (equals == std::string::npos ||
             !fields.emplace(line.substr(0, equals), line.substr(equals + 1)).second)) {
            return false;
        }
        line.clear();
    }
    return true;
}

// Replaced as a whole, so a power cut leaves the old or the new file. Read back.
bool write_result(const std::string &card, const std::string &gimbal, const std::string &sha, const char *state, int attempts,
                  const std::string &message)
{
    const std::string path = card + "/" + RESULT, temporary = card + "/A8GIMBAL_RESULT.TMP";
    const std::string text = "gimbal=" + gimbal + "\npackage_sha256=" + sha + "\nstate=" + state +
                             "\nattempts=" + std::to_string(attempts) + "\nmessage=" + message + "\n";
    std::vector<uint8_t> back;
    if (read_file(path, text.size(), back) && std::string(back.begin(), back.end()) == text) {
        return true;  // unchanged, so spare the card
    }
    const int file = open(temporary.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (file < 0) {
        return false;
    }
    const bool written = write(file, text.data(), text.size()) == static_cast<ssize_t>(text.size()) &&
                         fsync(file) == 0;
    if (close(file) != 0 || !written || rename(temporary.c_str(), path.c_str()) != 0) {
        return false;
    }
    const int directory = open(card.c_str(), O_RDONLY | O_DIRECTORY);
    if (directory < 0) {
        return false;
    }
    const bool synced = fsync(directory) == 0;
    close(directory);
    return synced && read_file(path, text.size(), back) && back.size() == text.size() &&
           memcmp(back.data(), text.data(), text.size()) == 0;
}

std::string digest_of(const std::vector<uint8_t> &data)
{
    Sha256 sha;
    uint8_t digest[32];
    sha.init();
    sha.update(data.data(), data.size());
    sha.finish(digest);
    std::string text;
    for (const uint8_t byte : digest) {
        constexpr char HEX[] = "0123456789abcdef";
        text += HEX[byte >> 4];
        text += HEX[byte & 15];
    }
    return text;
}

// One request with bounded retries. Returns false if no valid reply came.
bool ask(const Link &link, uint8_t type, const void *payload, size_t length, Status &status)
{
    static uint8_t sequence;
    uint8_t out[FRAME_MAX] = {SYNC_0, SYNC_1, type, ++sequence, static_cast<uint8_t>(length),
                              static_cast<uint8_t>(length >> 8)};
    if (length != 0) {
        memcpy(out + FRAME_HEAD, payload, length);
    }
    const uint32_t crc = crc32(out + 2, FRAME_HEAD - 2 + length);
    memcpy(out + FRAME_HEAD + length, &crc, 4);
    constexpr size_t REPLY_SIZE = FRAME_HEAD + sizeof(Status) + 4;
    for (int attempt = 0; attempt < TRIES; attempt++) {
        uint8_t in[512];
        const size_t count =
            link.exchange(link.context, out, FRAME_HEAD + length + 4, in, sizeof(in), REPLY_MS);
        for (size_t at = 0; count <= sizeof(in) && at + REPLY_SIZE <= count; at++) {
            uint32_t check;
            memcpy(&check, in + at + FRAME_HEAD + sizeof(Status), 4);
            if (in[at] == SYNC_0 && in[at + 1] == SYNC_1 && in[at + 2] == (type | REPLY) &&
                in[at + 3] == sequence && in[at + 4] == sizeof(Status) && in[at + 5] == 0 &&
                check == crc32(in + at + 2, FRAME_HEAD - 2 + sizeof(Status))) {
                memcpy(&status, in + at + FRAME_HEAD, sizeof(status));
                return true;
            }
        }
    }
    return false;
}

struct Package {
    Slot_Header header[SLOT_COUNT];
    const uint8_t *image[SLOT_COUNT];
};

bool open_package(const std::vector<uint8_t> &data, Package &package)
{
    Package_Header head;
    if (data.size() < sizeof(head)) {
        return false;
    }
    memcpy(&head, data.data(), sizeof(head));
    if (head.magic != PACKAGE_MAGIC || head.board != BOARD_A8_V3 || head.slots != SLOT_COUNT ||
        head.crc != crc32(&head, offsetof(Package_Header, crc))) {
        return false;
    }
    size_t at = sizeof(head);
    for (uint32_t slot = 0; slot < SLOT_COUNT; slot++) {
        Slot_Header &header = package.header[slot];
        if (data.size() - at < sizeof(header)) {
            return false;
        }
        memcpy(&header, data.data() + at, sizeof(header));
        at += sizeof(header);
        if (!header_ok(header, slot) || data.size() - at < header.image_size) {
            return false;
        }
        package.image[slot] = data.data() + at;
        at += header.image_size;
        Sha256 sha;
        uint8_t digest[32];
        sha.init();
        sha.update(package.image[slot], header.image_size);
        sha.finish(digest);
        if (!same_bytes(digest, header.sha256, sizeof(digest))) {
            return false;
        }
    }
    return at == data.size() && same_bytes(package.header[0].build, package.header[1].build, BUILD_ID);
}

const char *explain(Code code)
{
    switch (code) {
    case Code::NOT_READY: return "the gimbal is not healthy yet";
    case Code::MOTORS_ACTIVE: return "the gimbal motors are active";
    case Code::BAD_HEADER: return "the gimbal says the package does not fit it";
    case Code::REJECTED_BEFORE: return "this build failed on this gimbal before";
    case Code::CHECK_FAILED: return "the image in the gimbal did not pass its check";
    case Code::LOW_SUPPLY: return "the gimbal supply voltage is too low";
    case Code::FLASH_FAILED: return "the gimbal could not write its flash";
    default: return "the gimbal refused a request";
    }
}

// Asks for the image that already runs. The gimbal refuses, but that takes the request
// through its update path, and only a trial image that answers so is confirmed.
void probe(const Link &link, const Status &status)
{
    Slot_Header header{};
    header.magic = HEADER_MAGIC;
    header.board = BOARD_A8_V3;
    header.link_address = slot_image(status.slot == 0 ? 1 : 0);
    header.image_size = IMAGE_MIN;
    header.stage_interface = STAGE_INTERFACE;
    memcpy(header.build, status.build, BUILD_ID);
    header.crc = crc32(&header, offsetof(Slot_Header, crc));
    Status ignored;
    ask(link, BEGIN, &header, sizeof(header), ignored);
}

// Queries until a running trial has ended.
bool wait_for_trial(const Link &link, Status &status)
{
    for (uint32_t second = 0; second < TRIAL_WAIT_S; second++) {
        if (ask(link, QUERY, nullptr, 0, status)) {
            if (status.trial == 0) {
                return true;
            }
            if (status.healthy != 0) {
                probe(link, status);
            }
        }
        link.wait(link.context, 1000);
    }
    return false;
}

enum class Sent { DONE, RETRY_LATER, REFUSED };

Sent send_image(const Link &link, const Slot_Header &header, const uint8_t *image, Status &status,
                std::string &message)
{
    const auto request = [&](uint8_t type, const void *payload, size_t length) {
        if (!link.vehicle_disarmed(link.context)) {
            message = "stopped because the vehicle is not disarmed";
            return false;
        }
        if (!ask(link, type, payload, length, status)) {
            message = "the gimbal stopped answering";
            return false;
        }
        return true;
    };
    const auto refused = [&] {
        const Code code = static_cast<Code>(status.code);
        message = explain(code);
        return code == Code::BAD_HEADER || code == Code::REJECTED_BEFORE ? Sent::REFUSED
                                                                         : Sent::RETRY_LATER;
    };
    if (!request(BEGIN, &header, sizeof(header))) {
        return Sent::RETRY_LATER;
    }
    if (static_cast<Code>(status.code) != Code::OK || status.session != header.crc) {
        return refused();
    }
    uint32_t stalled = 0;
    while (status.next_offset < header.image_size) {
        const uint32_t offset = status.next_offset;
        const uint32_t left = header.image_size - offset;
        const uint32_t count = left < BLOCK ? left : BLOCK;
        uint8_t payload[PAYLOAD_MAX];
        memcpy(payload, &header.crc, 4);
        memcpy(payload + 4, &offset, 4);
        memcpy(payload + 8, image + offset, count);
        if (!request(DATA, payload, 8 + count)) {
            return Sent::RETRY_LATER;
        }
        const Code code = static_cast<Code>(status.code);
        if (code != Code::OK && code != Code::WRONG_OFFSET) {
            return refused();
        }
        stalled = status.next_offset == offset ? stalled + 1 : 0;
        if (stalled > TRIES || status.next_offset % BLOCK != 0) {
            if (status.next_offset != header.image_size) {
                message = "the transfer made no progress";
                return Sent::RETRY_LATER;
            }
        }
    }
    for (int poll = 0; poll < 100; poll++) {
        if (!request(FINISH, &header.crc, 4)) {
            return Sent::RETRY_LATER;
        }
        if (static_cast<Code>(status.code) == Code::OK) {
            return Sent::DONE;
        }
        if (static_cast<Code>(status.code) != Code::BUSY) {
            return refused();
        }
        link.wait(link.context, 20);
    }
    message = "the gimbal did not finish its check";
    return Sent::RETRY_LATER;
}

}  // namespace

Outcome update_from_card(const char *card_directory, const Link &link)
{
    const std::string card = card_directory;
    Status status{};
    bool answered = ask(link, QUERY, nullptr, 0, status);
    // After a common power-up the gimbal checks its image and levels first, which takes seconds.
    for (int second = 0; second < 10 && !answered; second++) {
        link.wait(link.context, 1000);
        answered = ask(link, QUERY, nullptr, 0, status);
    }
    if (answered && status.trial != 0) {
        wait_for_trial(link, status);
    }

    if (access((card + "/" + MANIFEST).c_str(), F_OK) != 0) {
        return Outcome::NOTHING_TO_DO;
    }
    Fields manifest, previous;
    const bool readable = read_fields(card + "/" + MANIFEST, manifest);
    const std::string sha = manifest["sha256"], name = manifest["package"];
    const bool manifest_ok = readable && manifest.size() == 5 && manifest["format"] == "1" &&
                             manifest["board"] == "siyi_a8" && manifest["install"] == "yes" &&
                             sha.size() == 64 && !name.empty() && name[0] != '.' &&
                             name.find('/') == std::string::npos;

    char gimbal[9] = "unknown";
    if (answered) {
        snprintf(gimbal, sizeof(gimbal), "%08x", static_cast<unsigned>(status.unit));
    }

    // A result counts for one package on one gimbal. One that cannot be read
    // counts as used up. Deleting the file starts again.
    int attempts = 0;
    const std::string result_path = card + "/" + RESULT;
    if (access(result_path.c_str(), F_OK) == 0) {
        if (!read_fields(result_path, previous)) {
            return Outcome::NOTHING_TO_DO;
        }
        if (previous["package_sha256"] == sha && (!answered || previous["gimbal"] == gimbal)) {
            const std::string &state = previous["state"];
            attempts = atoi(previous["attempts"].c_str());
            const bool open = state == "sending" || state == "trial" || state == "interrupted" ||
                              state == "gave_up" || state == "package_incomplete";
            if (!open || attempts < 0) {
                return Outcome::NOTHING_TO_DO;
            }
        }
    }
    const auto finish = [&](Outcome outcome, const char *state, const std::string &message) {
        return write_result(card, gimbal, sha, state, attempts, message) ? outcome : Outcome::CARD_NOT_WRITABLE;
    };
    if (!manifest_ok) {
        return finish(Outcome::REJECTED, "rejected", "the manifest is not valid");
    }
    std::vector<uint8_t> data;
    Package package;
    struct stat file;
    if (stat((card + "/" + name).c_str(), &file) == 0 && file.st_size > static_cast<off_t>(PACKAGE_MAX)) {
        return finish(Outcome::REJECTED, "rejected", "the package is larger than the gimbal can hold");
    }
    if (!read_file(card + "/" + name, PACKAGE_MAX, data) || digest_of(data) != sha) {
        // Not final: copying the package to the card again may complete it.
        return finish(Outcome::INTERRUPTED, "package_incomplete",
                      "the package is missing or its SHA-256 differs, so copy it again");
    }
    if (!open_package(data, package)) {
        return finish(Outcome::REJECTED, "rejected", "the package is not a valid A8 gimbal package");
    }
    if (!answered) {
        return Outcome::NO_UPDATER;
    }

    const Slot_Header &header = package.header[0];
    const auto settled = [&](Outcome &outcome) {
        if (same_bytes(status.build, header.build, BUILD_ID)) {
            outcome = finish(Outcome::INSTALLED, "installed", "the gimbal runs this package");
            return true;
        }
        if (same_bytes(status.rejected, header.build, BUILD_ID)) {
            outcome = finish(Outcome::ROLLED_BACK, "rolled_back",
                             "the new image failed its trial and the gimbal kept the previous one");
            return true;
        }
        return false;
    };
    Outcome outcome;
    if (status.trial == 0 && settled(outcome)) {
        return outcome;
    }
    if (attempts >= ATTEMPTS) {
        if (previous["state"] == "gave_up") {
            return Outcome::NOTHING_TO_DO;  // already reported
        }
        return finish(Outcome::REJECTED, "gave_up", "three attempts did not complete");
    }
    // A newly started gimbal needs a few seconds before it accepts an update.
    for (int second = 0; second < 30 && (status.healthy == 0 || status.trial != 0); second++) {
        link.wait(link.context, 1000);
        ask(link, QUERY, nullptr, 0, status);
    }
    if (status.slot >= SLOT_COUNT || status.healthy == 0 || status.trial != 0 ||
        !link.vehicle_disarmed(link.context)) {
        return finish(Outcome::INTERRUPTED, "interrupted",
                      "not started: the vehicle must be disarmed and the gimbal healthy");
    }
    attempts++;
    if (!write_result(card, gimbal, sha, "sending", attempts, "do not remove power")) {
        return Outcome::CARD_NOT_WRITABLE;
    }
    const uint32_t spare = 1 - status.slot;
    std::string message;
    const Sent sent = send_image(link, package.header[spare], package.image[spare], status, message);
    if (sent != Sent::DONE) {
        Status ignored;
        ask(link, ABORT, nullptr, 0, ignored);
        return sent == Sent::REFUSED ? finish(Outcome::REJECTED, "rejected", message)
                                     : finish(Outcome::INTERRUPTED, "interrupted", message);
    }
    if (!link.vehicle_disarmed(link.context)) {
        Status ignored;
        ask(link, ABORT, nullptr, 0, ignored);  // frees the gimbal at once. Nothing was activated
        return finish(Outcome::INTERRUPTED, "interrupted", "stopped because the vehicle is not disarmed");
    }
    if (!write_result(card, gimbal, sha, "trial", attempts, "the gimbal is testing the new image")) {
        return Outcome::CARD_NOT_WRITABLE;
    }
    ask(link, ACTIVATE, nullptr, 0, status);
    link.wait(link.context, 1000);
    if (wait_for_trial(link, status) && settled(outcome)) {
        return outcome;
    }
    return finish(Outcome::INTERRUPTED, "interrupted", "the gimbal did not report the outcome");
}

}  // namespace Self_Update
