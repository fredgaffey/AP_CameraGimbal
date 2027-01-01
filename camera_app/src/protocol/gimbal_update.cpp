#include "camera_app/gimbal_update.h"

#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/eventfd.h>
#include <sys/reboot.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include "../../../gimbal_mcu/selfupdate/camera_sender.h"
#include "../../../gimbal_mcu/selfupdate/format.h"
#include "../../../gimbal_mcu/selfupdate/sha256.h"
#include "apcam/target.h"
#include "binlog_version.h"
#include "camera_app/backend.h"
#include "camera_app/gimbal_mcu_link.h"
#include "camera_app/log.h"
#include "camera_app/mavlink_server.h"

using namespace Self_Update;

namespace {

using Fields = std::map<std::string, std::string>;
using Lock = std::unique_lock<std::mutex>;

constexpr char JOB[] = "job.txt", KNOWN[] = "known.txt", COUNT[] = "updates.txt", LAST[] = "last.txt";
constexpr char CAMERA_PART[] = "camera.bin", MANIFEST[] = "A8GIMBAL.TXT", PACKAGE[] = "A8GIMBAL.PKG",
               RESULT[] = "A8GIMBAL_RESULT.TXT";
constexpr size_t REPLY_SIZE = FRAME_HEAD + sizeof(Status) + 4;

std::mutex mutex;
std::condition_variable changed;
std::thread worker;
std::atomic<bool> stopping{false};
std::atomic<bool> unknown_ok{false};  // the user accepted an unknown vehicle state
std::atomic<bool> ask_only{false};    // send nothing new
int wake = -1;
// Under the mutex:
apcam_update_ipc view{};
std::string outgoing, incoming;
bool ask_status = false, gimbal_known = false, wanted = false, rollback = false, wanted_in_memory = false;
std::chrono::steady_clock::time_point job_start;
// Worker only:
bool counted = false;
std::string directory;  // of the running job

const char *setting(const char *name, const char *fallback)
{
#ifdef CAMERA_APP_SITL
    const char *value = getenv(name);
    if (value && *value) return value;
#else
    (void)name;
#endif
    return fallback;
}
std::string card() { return setting("CAMERA_APP_UPDATE_CARD", "/mnt"); }
std::string state_directory(bool in_memory)
{
    return (in_memory ? std::string(setting("CAMERA_APP_UPDATE_MEMORY", "/run")) : card()) + "/" APCAM_UPDATE_DIRECTORY;
}
std::string camera_version() { return setting("CAMERA_APP_UPDATE_VERSION", CA_FIRMWARE_VERSION); }

bool exists(const std::string &path) { return access(path.c_str(), F_OK) == 0; }
void sync_directory(const std::string &path)
{
    const int fd = open(path.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
    if (fd < 0) return;
    (void)fsync(fd);
    close(fd);
}
Fields read_fields(const std::string &path)
{
    Fields fields;
    char text[2048];
    FILE *file = fopen(path.c_str(), "re");
    if (!file) return fields;
    while (fgets(text, sizeof(text), file)) {
        text[strcspn(text, "\r\n")] = 0;
        char *equals = strchr(text, '=');
        if (!equals) continue;
        *equals = 0;
        fields[text] = equals + 1;
    }
    fclose(file);
    return fields;
}
// A power cut leaves the old or the new file.
bool write_text(const std::string &name, const std::string &text)
{
    const std::string path = directory + "/" + name, temporary = path + ".tmp";
    const int fd = open(temporary.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd < 0) return false;
    const bool ok = write(fd, text.data(), text.size()) == (ssize_t)text.size() && fsync(fd) == 0;
    if (close(fd) || !ok || rename(temporary.c_str(), path.c_str())) {
        (void)unlink(temporary.c_str());
        return false;
    }
    sync_directory(directory);
    return true;
}
bool write_fields(const std::string &name, const Fields &fields)
{
    std::string text;
    for (const auto &[key, value] : fields) text += key + "=" + value + "\n";
    return write_text(name, text);
}
void remove_file(const std::string &name) { (void)unlink((directory + "/" + name).c_str()); }

// SHA-256 of a part of a file, which is also copied if a name is given. Empty on failure.
std::string copy_part(int source, uint64_t offset, uint64_t size, const std::string &name)
{
    const std::string path = directory + "/" + name;
    int output = -1;
    if (!name.empty() && (output = open(path.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644)) < 0) return "";
    Sha256 sha;
    sha.init();
    bool ok = true;
    static uint8_t buffer[65536];
    while (size && ok) {
        const ssize_t got = pread(source, buffer, size < sizeof(buffer) ? size : sizeof(buffer), (off_t)offset);
        ok = got > 0 && (output < 0 || write(output, buffer, (size_t)got) == got);
        if (!ok) break;
        sha.update(buffer, (size_t)got);
        offset += (uint64_t)got;
        size -= (uint64_t)got;
    }
    if (output >= 0) {
        ok = ok && fsync(output) == 0;
        ok = close(output) == 0 && ok;
        if (!ok) (void)unlink(path.c_str());
    }
    if (!ok) return "";
    uint8_t digest[32];
    sha.finish(digest);
    std::string text;
    char hex[3];
    for (const uint8_t byte : digest) {
        snprintf(hex, sizeof(hex), "%02x", byte);
        text += hex;
    }
    return text;
}
std::string hash_file(const std::string &path)
{
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    struct stat st;
    if (fd < 0) return "";
    const std::string text = fstat(fd, &st) == 0 ? copy_part(fd, 0, (uint64_t)st.st_size, "") : "";
    close(fd);
    return text;
}
std::string build_text(const uint8_t *build)
{
    char text[BUILD_ID * 2 + 1] = "";
    for (unsigned i = 0; i < BUILD_ID; i++) snprintf(text + 2 * i, 3, "%02x", build[i]);
    return text;
}
// The build in a package's first slot header. The sender checks the rest.
std::string package_build(const std::string &path)
{
    Slot_Header header{};
    const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return "";
    const bool ok = pread(fd, &header, sizeof(header), sizeof(Package_Header)) == (ssize_t)sizeof(header) && header_ok(header, 0);
    close(fd);
    return ok ? build_text(header.build) : "";
}

void show(apcam_update_phase phase, uint8_t percent)
{
    const Lock lock(mutex);
    view.phase = phase;
    view.percent = percent;
}
bool vehicle_ok()
{
    const Lock lock(mutex);
    if (ask_only) return false;
    return view.vehicle == APCAM_VEHICLE_DISARMED || (view.vehicle == APCAM_VEHICLE_UNKNOWN && unknown_ok);
}
std::string running_build()
{
    const Lock lock(mutex);
    return view.gimbal_answers ? view.gimbal_build : "";
}

void sleep_ms(uint32_t ms)
{
    Lock lock(mutex);
    changed.wait_for(lock, std::chrono::milliseconds(ms), [] { return stopping.load(); });
}

// Counted before the erase, so that a power cut cannot hide one.
void count_update()
{
    uint32_t unit;
    {
        const Lock lock(mutex);
        unit = view.unit;
    }
    char key[9];
    snprintf(key, sizeof(key), "%08x", (unsigned)unit);
    Fields counts = read_fields(directory + "/" + COUNT);
    counts[key] = std::to_string(strtoul(counts[key].c_str(), nullptr, 10) + 1);
    if (!write_fields(COUNT, counts)) ca_log("gimbal update counter was not saved");
    const Lock lock(mutex);
    view.updates = (uint32_t)strtoul(counts[key].c_str(), nullptr, 10);
}

size_t exchange(void *, const uint8_t *data, size_t length, uint8_t *reply, size_t capacity, uint32_t timeout_ms)
{
    if (length >= FRAME_HEAD + 8 && data[2] == DATA) {
        uint32_t offset;
        memcpy(&offset, data + FRAME_HEAD + 4, 4);
        const Lock lock(mutex);
        if (view.phase == APCAM_UPDATE_CHECKING) view.phase = APCAM_UPDATE_SENDING;
        view.percent = (uint8_t)(5 + 85ULL * offset / IMAGE_MAX);
    }
    if (data[2] == BEGIN && !counted && !directory.empty()) {
        Slot_Header header;
        memcpy(&header, data + FRAME_HEAD, sizeof(header));
        if (build_text(header.build) != running_build()) {
            counted = true;
            count_update();
        }
    }
    Lock lock(mutex);
    if (data[2] == ACTIVATE && view.phase == APCAM_UPDATE_SENDING) {
        view.phase = APCAM_UPDATE_TRIAL;
        view.percent = 92;
    }
    // Stock firmware must never receive these frames.
    if (!gimbal_known || stopping) {
        changed.wait_for(lock, std::chrono::milliseconds(timeout_ms), [] { return stopping.load(); });
        return 0;
    }
    incoming.clear();
    outgoing.assign((const char *)data, length);
    const uint64_t one = 1;
    (void)!write(wake, &one, sizeof(one));
    size_t found = 0;
    changed.wait_for(lock, std::chrono::milliseconds(timeout_ms), [&] {
        for (size_t at = 0; at + REPLY_SIZE <= incoming.size() && !found; at++) {
            const uint8_t *frame = (const uint8_t *)incoming.data() + at;
            uint32_t crc;
            memcpy(&crc, frame + REPLY_SIZE - 4, 4);
            if (frame[0] != SYNC_0 || frame[1] != SYNC_1 || frame[2] != (data[2] | REPLY) || frame[3] != data[3] ||
                crc != crc32(frame + 2, REPLY_SIZE - 6)) continue;
            found = REPLY_SIZE;
            memcpy(reply, frame, found <= capacity ? found : 0);
        }
        return found || stopping;
    });
    if (!found) return 0;
    Status status;
    memcpy(&status, reply + FRAME_HEAD, sizeof(status));
    view.gimbal_answers = 1;
    view.healthy = status.healthy;
    view.trial = status.trial;
    view.unit = status.unit;
    snprintf(view.gimbal_build, sizeof(view.gimbal_build), "%s", build_text(status.build).c_str());
    for (size_t i = 0; i < sizeof(status.version); i++) {
        const char c = status.version[i];
        view.gimbal_version[i] = !c || (c >= 0x20 && c < 0x7f) ? c : '?';
    }
    view.gimbal_version[sizeof(status.version)] = 0;
    return found;
}

const Link LINK = {nullptr, exchange, [](void *, uint32_t ms) { sleep_ms(ms); }, [](void *) { return vehicle_ok(); }};

bool query()
{
    static uint8_t sequence;
    uint8_t frame[FRAME_HEAD + 4] = {SYNC_0, SYNC_1, QUERY, ++sequence, 0, 0}, reply[REPLY_SIZE];
    const uint32_t crc = crc32(frame + 2, FRAME_HEAD - 2);
    memcpy(frame + FRAME_HEAD, &crc, 4);
    for (int attempt = 0; attempt < 2; attempt++)
        if (exchange(nullptr, frame, sizeof(frame), reply, sizeof(reply), 300)) return true;
    const Lock lock(mutex);
    view.gimbal_answers = 0;
    return false;
}

void finish(apcam_update_outcome outcome, const std::string &message)
{
    (void)query();
    const std::string gimbal = running_build();
    char name[32];
    {
        const Lock lock(mutex);
        snprintf(name, sizeof(name), "%s", view.gimbal_version);
    }
    const std::string text = message + " Gimbal: " + (gimbal.empty() ? "no answer" : std::string(name) + " (" + gimbal + ")") +
                             ". Camera: " + camera_version() + ".";
    write_fields(LAST, {{"outcome", std::to_string(outcome)}, {"message", text}});
    // The job ends here: what is left of it must not run at the next start.
    for (const char *file : {JOB, MANIFEST, PACKAGE, RESULT, CAMERA_PART, APCAM_UPDATE_INCOMING}) remove_file(file);
    sync_directory(directory);
    ca_log("gimbal update: %s", text.c_str());
    const Lock lock(mutex);
    view.phase = APCAM_UPDATE_IDLE;
    view.outcome = outcome;
    view.percent = 100;
    view.job_ms = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - job_start).count();
    snprintf(view.message, sizeof(view.message), "%s", text.c_str());
}

// Keeps the running package and the one before it, under their build names.
void remember(const std::string &before, const std::string &build, const std::string &package)
{
    if (!exists(directory + "/" + build + ".pkg"))
        (void)rename((directory + "/" + package).c_str(), (directory + "/" + build + ".pkg").c_str());
    std::string previous = before;
    if (previous == build) previous = read_fields(directory + "/" + KNOWN)["previous"];
    if (!exists(directory + "/" + previous + ".pkg")) previous.clear();
    if (!write_fields(KNOWN, {{"current", build}, {"previous", previous}})) return;
    if (DIR *listing = opendir(directory.c_str())) {
        while (const dirent *entry = readdir(listing)) {
            const std::string name = entry->d_name;
            if (name.size() == 20 && name.substr(16) == ".pkg" && name.substr(0, 16) != build && name.substr(0, 16) != previous)
                remove_file(name);
        }
        closedir(listing);
    }
    const Lock lock(mutex);
    snprintf(view.previous_build, sizeof(view.previous_build), "%s", previous.c_str());
}

std::string gimbal_message() { return read_fields(directory + "/" + RESULT)["message"]; }

// Hands a package to the card updater.
Outcome install(const std::string &package, const std::string &sha)
{
    if (!write_text(MANIFEST, "format=1\nboard=siyi_a8\npackage=" + package + "\nsha256=" + sha + "\ninstall=yes\n"))
        return Outcome::CARD_NOT_WRITABLE;
    counted = false;
    return update_from_card(directory.c_str(), LINK);
}

void restart_camera()
{
    ca_log("restarting the camera for its update");
#ifdef CAMERA_APP_SITL
    write_text("restart-requested", "");
#else
    sync();
    sleep_ms(2000);
    reboot(RB_AUTOBOOT);
#endif
}

// The gimbal runs its new image. Now the camera half, which the boot loader installs.
void update_camera(Fields job)
{
    const std::string target = card() + "/" APCAM_UPDATE_CAMERA_FILE, source = directory + "/" + CAMERA_PART;
    show(APCAM_UPDATE_CAMERA, 97);
    std::string problem;
    if (hash_file(source) != job["camera_sha256"]) problem = "the stored camera firmware is damaged";
    else if (exists(target)) problem = "another camera update is waiting on the card";
    else if (!vehicle_ok()) problem = "the vehicle is not known to be disarmed";
    job["phase"] = "camera";
    if (problem.empty() && !write_fields(JOB, job)) problem = "the card cannot be written";
    if (problem.empty() && rename(source.c_str(), target.c_str())) problem = strerror(errno);
    if (!problem.empty()) {
        job["phase"] = "restore";
        job["why"] = problem;
        write_fields(JOB, job);
        return;
    }
    sync_directory(card());
    restart_camera();
}

// The camera half failed, so the gimbal goes back: the two then are the pair that worked.
void restore(Fields job)
{
    show(APCAM_UPDATE_RESTORING, 97);
    const std::string from = job["from"], package = from + ".pkg", why = "The camera update failed: " + job["why"] + ".";
    if (from.empty() || !exists(directory + "/" + package)) {
        finish(APCAM_UPDATE_MIXED, why + " The gimbal keeps its new firmware, because this card has no copy of the earlier one.");
        return;
    }
    const Outcome outcome = install(package, hash_file(directory + "/" + package));
    if (stopping) return;
    if (outcome == Outcome::INSTALLED) {
        remember(job["to"], from, package);
        finish(APCAM_UPDATE_UNCHANGED, why + " The gimbal went back to its earlier firmware.");
    } else {
        finish(APCAM_UPDATE_MIXED, why + " The gimbal could not go back: " + gimbal_message() + ".");
    }
}

// Runs or resumes the job in job.txt. may_send is false after a restart: then the gimbal is
// only asked how a job that was cut off ended.
void run_job(bool may_send)
{
    Fields job = read_fields(directory + "/" + JOB);
    unknown_ok = job["unknown_ok"] == "1";
    if (job["phase"] == "gimbal") {
        ask_only = !may_send;
        const Outcome outcome = install(job["package"], job["gimbal_sha256"]);
        ask_only = false;
        if (stopping) return;
        switch (outcome) {
        case Outcome::INSTALLED:
            remember(job["from"], job["to"], job["package"]);
            break;
        case Outcome::ROLLED_BACK:
            finish(APCAM_UPDATE_UNCHANGED, "The new gimbal image did not become healthy, so the gimbal went back.");
            return;
        default: {
            // An activated image decides for itself, so ask what runs.
            std::string reason = gimbal_message();
            if (outcome == Outcome::NO_UPDATER) reason = "the gimbal does not take updates";
            if (outcome == Outcome::CARD_NOT_WRITABLE) reason = "the card cannot be written";
            (void)query();
            const std::string now = running_build();
            finish(!now.empty() && now == job["from"] ? APCAM_UPDATE_UNCHANGED : APCAM_UPDATE_UNCERTAIN, "Not installed: " + reason + ".");
            return;
        }
        }
        if (job["camera"].empty() || job["camera"] == camera_version()) {
            finish(APCAM_UPDATE_DONE, "Installed.");
            return;
        }
        update_camera(job);
        job = read_fields(directory + "/" + JOB);
        if (job["phase"] != "restore") return;
    } else if (job["phase"] == "camera") {
        if (job["camera"] == camera_version()) {
            finish(APCAM_UPDATE_DONE, "Both halves are installed.");
            return;
        }
        // Not taken by the boot loader, or this is an older camera firmware.
        (void)unlink((card() + "/" APCAM_UPDATE_CAMERA_FILE).c_str());
        job["phase"] = "restore";
        job["why"] = "it started again with its earlier firmware";
        write_fields(JOB, job);
    }
    if (job["phase"] == "restore") {
        restore(job);
    } else {
        finish(APCAM_UPDATE_UNCHANGED, "The stored job was not valid.");
    }
}

// Checks an upload in full and turns it into a job. Returns what is wrong, or an empty text.
std::string prepare(bool in_memory)
{
    const std::string upload = directory + "/" APCAM_UPDATE_INCOMING;
    const int fd = open(upload.c_str(), O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    struct stat st;
    if (fd < 0) return "the upload is missing";
    struct Closer { int fd; ~Closer() { close(fd); } } closer{fd};
    char head[APCAM_UPDATE_HEAD + 1] = "";
    if (fstat(fd, &st) || pread(fd, head, APCAM_UPDATE_HEAD, 0) < 16) return "the file is too short";
    uint64_t gimbal_at = 0, gimbal_size = (uint64_t)st.st_size;
    Fields job = {{"phase", "gimbal"}, {"package", PACKAGE}, {"unknown_ok", unknown_ok ? "1" : "0"}};
    std::string expected;
    if (!strncmp(head, APCAM_UPDATE_TITLE, strlen(APCAM_UPDATE_TITLE))) {
        Fields fields;
        char *save = nullptr;
        for (char *line = strtok_r(head, "\n", &save); line; line = strtok_r(nullptr, "\n", &save))
            if (char *equals = strchr(line, '=')) fields[std::string(line, equals)] = equals + 1;
        gimbal_at = APCAM_UPDATE_HEAD;
        gimbal_size = strtoull(fields["gimbal_size"].c_str(), nullptr, 10);
        const uint64_t camera_size = strtoull(fields["camera_size"].c_str(), nullptr, 10);
        expected = fields["gimbal_sha256"];
        if (fields["board"] != "siyi_a8") return "the file is for another camera";
        // The new gimbal firmware first runs with the camera firmware of now.
        if (fields["link"] != std::to_string(APCAM_GMCU_LAYOUT)) return "the gimbal firmware in it does not work with this camera firmware";
        if (gimbal_size > APCAM_UPDATE_GIMBAL_MAX || !camera_size || fields["camera_version"].empty() || fields["camera_version"].size() > 47 ||
            expected.size() != 64 || gimbal_at + gimbal_size + camera_size != (uint64_t)st.st_size) return "the file is damaged or incomplete";
        if (in_memory) return "a file for both halves needs a card in the camera";
        job["camera"] = fields["camera_version"];
        job["camera_sha256"] = fields["camera_sha256"];
        if (copy_part(fd, gimbal_at + gimbal_size, camera_size, CAMERA_PART) != fields["camera_sha256"])
            return "the camera firmware in the file is damaged, or the card is full";
    }
    if (gimbal_size > APCAM_UPDATE_GIMBAL_MAX) return "the file is too large for a gimbal package";
    job["gimbal_sha256"] = copy_part(fd, gimbal_at, gimbal_size, PACKAGE);
    if (job["gimbal_sha256"].empty()) return "the package could not be stored: the card is full or failing";
    if (!expected.empty() && expected != job["gimbal_sha256"]) return "the gimbal package in the file is damaged";
    job["to"] = package_build(directory + "/" + PACKAGE);
    if (job["to"].empty()) return "this is not a gimbal package";
    job["from"] = running_build();
    remove_file(RESULT);
    return write_fields(JOB, job) ? "" : "the card cannot be written";
}
std::string prepare_rollback()
{
    const std::string build = read_fields(directory + "/" + KNOWN)["previous"], package = build + ".pkg";
    const std::string sha = build.empty() ? "" : hash_file(directory + "/" + package);
    if (sha.empty()) return "there is no earlier gimbal package here";
    remove_file(RESULT);
    return write_fields(JOB, {{"phase", "gimbal"}, {"package", package}, {"unknown_ok", unknown_ok ? "1" : "0"},
                              {"gimbal_sha256", sha}, {"from", running_build()}, {"to", build}}) ? "" : "the card cannot be written";
}

void load(const std::string &from)
{
    Fields last = read_fields(from + "/" + LAST), known = read_fields(from + "/" + KNOWN), counts = read_fields(from + "/" + COUNT);
    const Lock lock(mutex);
    char key[9];
    snprintf(key, sizeof(key), "%08x", (unsigned)view.unit);
    view.updates = (uint32_t)strtoul(counts[key].c_str(), nullptr, 10);
    if (last.empty() && known.empty()) return;
    view.outcome = (uint8_t)atoi(last["outcome"].c_str());
    snprintf(view.message, sizeof(view.message), "%s", last["message"].c_str());
    snprintf(view.previous_build, sizeof(view.previous_build), "%s", known["previous"].c_str());
}

void begin(apcam_update_phase phase)
{
    const Lock lock(mutex);
    view.phase = phase;
    view.percent = 1;
    view.outcome = APCAM_UPDATE_NONE;
    view.message[0] = 0;
    view.job++;
    job_start = std::chrono::steady_clock::now();
}

// A job cut off by a restart, then the files that the owner put on the card.
void at_start()
{
    for (int i = 0; i < 300 && !stopping; i++) {
        {
            const Lock lock(mutex);
            if (gimbal_known) break;
        }
        sleep_ms(100);
    }
    for (const bool in_memory : {true, false}) {
        directory = state_directory(in_memory);
        remove_file(APCAM_UPDATE_PARTIAL);
        if (stopping) continue;
        if (!exists(directory + "/" + JOB)) {
            // Cut off before there was a job, or a last write that was lost.
            bool found = false;
            for (const char *file : {APCAM_UPDATE_INCOMING, PACKAGE, MANIFEST, CAMERA_PART}) found |= exists(directory + "/" + file);
            if (!found) continue;
            begin(APCAM_UPDATE_CHECKING);
            finish(APCAM_UPDATE_UNCHANGED, "Nothing was sent: the camera restarted while it checked the file.");
            continue;
        }
        begin(APCAM_UPDATE_TRIAL);
        // Give the vehicle time to say that it is armed.
        for (int i = 0; i < 30 && !stopping; i++) {
            {
                const Lock lock(mutex);
                if (view.vehicle != APCAM_VEHICLE_UNKNOWN) break;
            }
            sleep_ms(atoi(setting("CAMERA_APP_UPDATE_WAIT_MS", "1000")));
        }
        (void)query();
        run_job(false);
    }
    unknown_ok = false;
    directory.clear();
    if (stopping) return;
    bool known;
    {
        const Lock lock(mutex);
        known = gimbal_known;
        view.phase = APCAM_UPDATE_TRIAL;
    }
    if (known) ca_log("gimbal update from the card: outcome %d", (int)update_from_card(card().c_str(), LINK));
    show(APCAM_UPDATE_IDLE, 0);
}

void run()
{
    at_start();
    (void)query();
    load(state_directory(true));
    load(state_directory(false));
    for (;;) {
        bool start, in_memory, back;
        {
            Lock lock(mutex);
            changed.wait(lock, [] { return stopping || wanted || ask_status; });
            if (stopping) return;
            start = wanted;
            back = rollback;
            in_memory = wanted_in_memory;
            wanted = ask_status = false;
        }
        if (!start) {
            if (query()) load(state_directory(in_memory));
            continue;
        }
        directory = state_directory(in_memory);
        const std::string problem = !query() ? "the gimbal does not take updates" : back ? prepare_rollback() : prepare(in_memory);
        if (!problem.empty()) finish(APCAM_UPDATE_UNCHANGED, "Nothing was sent: " + problem + ".");
        else run_job(true);
        unknown_ok = false;
    }
}

}  // namespace

int ca_gimbal_update_open()
{
    wake = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (wake < 0) return -1;
    stopping = false;
    view.phase = APCAM_UPDATE_CHECKING;  // until the worker has looked at what was left
    sigset_t all, before;
    sigfillset(&all);
    pthread_sigmask(SIG_SETMASK, &all, &before);
    worker = std::thread(run);
    pthread_sigmask(SIG_SETMASK, &before, nullptr);
    return 0;
}
int ca_gimbal_update_fd() { return wake; }

void ca_gimbal_update_service(ca_backend *backend, ca_mavlink_server *mavlink)
{
    timespec time;
    clock_gettime(CLOCK_MONOTONIC, &time);
    const uint64_t now = (uint64_t)time.tv_sec * 1000U + (uint64_t)time.tv_nsec / 1000000U;
    const ca_gimbal_mcu_link *mcu = ca_backend_gimbal_mcu(backend);
    std::string data;
    {
        const Lock lock(mutex);
        gimbal_known = mcu->known();
        view.motors = mcu->fresh(now) && mcu->status().state == APCAM_GMCU_ACTIVE;
        view.vehicle = ca_mavlink_server_vehicle_state(mavlink);
        uint64_t count;
        if (wake < 0 || read(wake, &count, sizeof(count)) < 0) return;
        data.swap(outgoing);
    }
    if (!data.empty() && ca_backend_write_gimbal(backend, (const uint8_t *)data.data(), data.size()) < 0)
        ca_log("gimbal update: UART write failed");
}
void ca_gimbal_update_received(const uint8_t *data, size_t length)
{
    const Lock lock(mutex);
    if (incoming.size() > 4096) incoming.erase(0, incoming.size() - REPLY_SIZE);
    incoming.append((const char *)data, length);
    changed.notify_all();
}
void ca_gimbal_update_request(apcam_update_ipc &packet)
{
    const Lock lock(mutex);
    const apcam_update_ipc request = packet;
    packet = view;
    packet.magic = request.magic;
    packet.action = request.action;
    packet.in_memory = request.in_memory;
    packet.result = 0;
    snprintf(packet.camera_version, sizeof(packet.camera_version), "%s", camera_version().c_str());
    if (view.phase != APCAM_UPDATE_IDLE)
        packet.job_ms = (uint32_t)std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - job_start).count();
    if (request.action == APCAM_UPDATE_STATUS) {
        if (view.phase == APCAM_UPDATE_IDLE && !wanted) {
            wanted_in_memory = request.in_memory;
            ask_status = true;
            changed.notify_all();
        }
        return;
    }
    if (request.action < APCAM_UPDATE_MAY_START || request.action > APCAM_UPDATE_ROLLBACK) packet.result = -EINVAL;
    else if (!gimbal_known) packet.result = -ENODEV;
    else if (view.phase != APCAM_UPDATE_IDLE || wanted) packet.result = -EALREADY;
    else if (view.vehicle == APCAM_VEHICLE_ARMED) packet.result = -EPERM;
    else if (view.vehicle == APCAM_VEHICLE_UNKNOWN && !request.unknown_ok) packet.result = -EAGAIN;
    else if (view.motors) packet.result = -EBUSY;
    if (packet.result || request.action == APCAM_UPDATE_MAY_START) return;
    wanted = true;
    rollback = request.action == APCAM_UPDATE_ROLLBACK;
    wanted_in_memory = request.in_memory;
    unknown_ok = request.unknown_ok;
    view.phase = APCAM_UPDATE_CHECKING;
    view.percent = 1;
    view.outcome = APCAM_UPDATE_NONE;
    view.message[0] = 0;
    view.job++;
    job_start = std::chrono::steady_clock::now();
    packet.job = view.job;
    changed.notify_all();
}
void ca_gimbal_update_close()
{
    {
        const Lock lock(mutex);
        stopping = true;
        changed.notify_all();
    }
    if (worker.joinable()) worker.join();
    if (wake >= 0) close(wake);
    wake = -1;
}
