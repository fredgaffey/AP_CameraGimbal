// Gimbal updates over the network. Compiled only with APCAM_GIMBAL_UPDATE=1.
// This side stores an upload and hands it over. The camera app checks and installs it
// (camera_app/src/protocol/gimbal_update.cpp). See gimbal_mcu/docs/network-update.md.
#include "../include/apcam/gimbal_update.h"

static_assert(__builtin_strcmp(APCAM_UPDATE_CAMERA_FILE, FIRMWARE_INSTALL_NAME) == 0, "");

// Zero, or a negative errno.
static int update_exchange(apcam_update_ipc &packet)
{
    apcam_update_ipc reply{};
    char error[256];
    packet.magic = APCAM_UPDATE_MAGIC;
    if (!local_exchange(&packet, &reply, sizeof(reply), timeval{2, 0}, error, sizeof(error))) return -EHOSTDOWN;
    if (reply.magic != packet.magic || reply.action != packet.action) return -EHOSTDOWN;
    packet = reply;
    return reply.result;
}

struct update_refusal {
    int result, status;
    const char *reason, *code, *message;
};
static const update_refusal &update_refusal_for(int result)
{
    static const update_refusal refusals[] = {
        {-EPERM, 409, "Conflict", "armed", "Refused: the vehicle is armed."},
        {-EAGAIN, 409, "Conflict", "vehicle_unknown",
         "Refused: it is not known whether the vehicle is armed. On the bench, confirm that and try again."},
        {-EBUSY, 409, "Conflict", "motors", "Refused: the gimbal motors are on. Switch them off first."},
        {-EALREADY, 409, "Conflict", "update_running", "Refused: another update is running."},
        {-ENODEV, 503, "Service Unavailable", "gimbal_unavailable", "The gimbal does not run firmware that takes updates, or does not answer."},
        {-EHOSTDOWN, 503, "Service Unavailable", "camera_unavailable", "The camera application does not answer."},
        {-EACCES, 403, "Forbidden", "csrf", "The page is out of date. Load it again."},
        {-EFBIG, 413, "Payload Too Large", "size", "The file is empty or too large."},
        {-EBADMSG, 400, "Bad Request", "incomplete", "The upload was cut off. Nothing was changed."},
        {-ENOSPC, 507, "Insufficient Storage", "full", "There is not enough free space. Nothing was changed."},
    };
    for (const update_refusal &refusal : refusals)
        if (refusal.result == result) return refusal;
    static const update_refusal other = {0, 500, "Internal Server Error", "storage", "The upload could not be stored. Nothing was changed."};
    return other;
}
static void send_update_refusal(int fd, int result)
{
    const update_refusal &refusal = update_refusal_for(result);
    APC_StringBuffer json;
    json.appendf("{\"ok\":false,\"error\":\"%s\",\"message\":", refusal.code);
    json_text(json, refusal.message);
    send_gimbal_json(fd, refusal.status, refusal.reason, json);
}

// The card, or camera memory if there is none.
static bool update_directory(char *path, size_t size)
{
#ifdef MT11_WEB_SITL
    const bool card = getenv("APCAM_UPDATE_NO_CARD") == nullptr;
#else
    const bool card = is_mounted(MEDIA_ROOT);
#endif
    snprintf(path, size, "%s/" APCAM_UPDATE_DIRECTORY, card ? MEDIA_ROOT : RUNTIME_DIR);
    return card;
}

static void send_update_status(int fd)
{
    static const char *const vehicles[] = {"unknown", "disarmed", "armed"};
    static const char *const phases[] = {"idle", "checking", "sending", "trial", "camera", "restoring"};
    static const char *const outcomes[] = {"none", "done", "unchanged", "mixed", "uncertain"};
    char directory[PATH_MAX];
    apcam_update_ipc packet{};
    packet.action = APCAM_UPDATE_STATUS;
    packet.in_memory = !update_directory(directory, sizeof(directory));
    const bool known = update_exchange(packet) == 0;
    APC_StringBuffer json;
    json.appendf("{\"csrf\":\"%s\",\"camera_running\":%s,\"default_password\":%s,\"storage\":\"%s\"", csrf_token,
                 known ? "true" : "false", check_password("admin", 5, "ardupilot", 9) == 1 ? "true" : "false",
                 packet.in_memory ? "memory" : "card");
    if (known) {
        json_name(json, "vehicle", vehicles, 3, packet.vehicle, true);
        json_name(json, "phase", phases, 6, packet.phase, true);
        json_name(json, "outcome", outcomes, 5, packet.outcome, true);
        json.appendf(",\"percent\":%u,\"motors_on\":%s,\"gimbal_answers\":%s,\"gimbal_healthy\":%s,\"gimbal_trial\":%s"
                     ",\"gimbal_unit\":\"%08" PRIx32 "\",\"updates\":%" PRIu32 ",\"job\":%" PRIu32 ",\"job_ms\":%" PRIu32,
                     packet.percent, packet.motors ? "true" : "false", packet.gimbal_answers ? "true" : "false",
                     packet.healthy ? "true" : "false", packet.trial ? "true" : "false", packet.unit, packet.updates,
                     packet.job, packet.job_ms);
        const struct { const char *key, *text; } texts[] = {
            {"gimbal_build", packet.gimbal_build}, {"gimbal_version", packet.gimbal_version},
            {"previous_build", packet.previous_build}, {"camera_version", packet.camera_version}, {"message", packet.message}};
        for (const auto &item : texts) {
            json.appendf(",\"%s\":", item.key);
            json_text(json, item.text);
        }
    }
    send_gimbal_json(fd, 200, "OK", json);
}

static void send_update_started(int fd, const apcam_update_ipc &packet)
{
    APC_StringBuffer json;
    json.appendf("{\"ok\":true,\"job\":%" PRIu32, packet.job);
    send_gimbal_json(fd, 202, "Accepted", json);
}

static void handle_gimbal_upload(int fd, const APC_HTTPRequest *request, const char *peer)
{
    char directory[PATH_MAX], partial[PATH_MAX + 16], complete[PATH_MAX + 16], text[16];
    struct statvfs space;
    size_t received = 0;
    if (!valid_csrf_header(request)) {
        log_message("CSRF check failed from %s for gimbal update", peer);
        send_update_refusal(fd, -EACCES);
        return;
    }
    if (!request->content_length || request->content_length > MAX_FIRMWARE_SIZE + APCAM_UPDATE_HEAD + APCAM_UPDATE_GIMBAL_MAX) {
        send_update_refusal(fd, -EFBIG);
        return;
    }
    apcam_update_ipc packet{};
    packet.in_memory = !update_directory(directory, sizeof(directory));
    packet.unknown_ok = find_header(request, "X-Vehicle-Unknown", text, sizeof(text)) && !strcmp(text, "accept");
    const apcam_update_ipc wish = packet;
    // One upload at a time, of either kind. A second browser is refused, not queued.
    APC_FileDescriptor lock(open(UPGRADE_LOCK_PATH, O_RDWR | O_CREAT | O_CLOEXEC, 0600));
    if (lock.get() < 0 || flock(lock.get(), LOCK_EX | LOCK_NB) < 0) {
        send_update_refusal(fd, -EALREADY);
        return;
    }
    packet.action = APCAM_UPDATE_MAY_START;
    int result = update_exchange(packet);
    if (result) {
        send_update_refusal(fd, result);
        return;
    }
    snprintf(partial, sizeof(partial), "%s/" APCAM_UPDATE_PARTIAL, directory);
    snprintf(complete, sizeof(complete), "%s/" APCAM_UPDATE_INCOMING, directory);
    if (mkdir(directory, 0755) < 0 && errno != EEXIST) {
        send_update_refusal(fd, errno == ENOSPC ? -ENOSPC : -EIO);
        return;
    }
    // Room for the upload, its parts, and the package kept for going back.
    if (statvfs(directory, &space) < 0 ||
        (uint64_t)space.f_bavail * space.f_frsize < 2 * (uint64_t)request->content_length + 1024U * 1024U) {
        send_update_refusal(fd, -ENOSPC);
        return;
    }
    (void)unlink(partial);
    APC_FileDescriptor output(open(partial, O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC | O_NOFOLLOW, 0600));
    if (output.get() < 0) result = -EIO;
    else if (!receive_upload_body(fd, request, output.get(), &received)) result = errno == ENOSPC ? -ENOSPC : -EBADMSG;
    else if (fsync(output.get()) < 0) result = errno == ENOSPC ? -ENOSPC : -EIO;
    output.reset();
    if (!result && rename(partial, complete) < 0) result = -EIO;
    if (!result) {
        // Asked again: the vehicle may have been armed during the upload.
        packet = wish;
        packet.action = APCAM_UPDATE_START;
        result = update_exchange(packet);
    }
    if (result) {
        (void)unlink(partial);
        (void)unlink(complete);
        log_message("gimbal update from %s refused after %zu bytes: %s", peer, received, update_refusal_for(result).code);
        send_update_refusal(fd, result);
        return;
    }
    log_message("gimbal update of %zu bytes from %s accepted", received, peer);
    send_update_started(fd, packet);
}

static void handle_gimbal_rollback(int fd, const APC_HTTPRequest *request, const char *peer)
{
    char directory[PATH_MAX];
    size_t length = 0;
    char *unknown = form_value(request, "vehicle_unknown", &length);
    apcam_update_ipc packet{};
    packet.action = APCAM_UPDATE_ROLLBACK;
    packet.in_memory = !update_directory(directory, sizeof(directory));
    packet.unknown_ok = unknown && !strcmp(unknown, "accept");
    free(unknown);
    APC_FileDescriptor lock(open(UPGRADE_LOCK_PATH, O_RDWR | O_CREAT | O_CLOEXEC, 0600));
    const int result = lock.get() < 0 || flock(lock.get(), LOCK_EX | LOCK_NB) < 0 ? -EALREADY : update_exchange(packet);
    if (result) {
        send_update_refusal(fd, result);
        return;
    }
    log_message("return to the previous gimbal firmware requested by %s", peer);
    send_update_started(fd, packet);
}

// The camera's own upgrade would restart it in the middle of a gimbal update.
static bool gimbal_update_running()
{
    apcam_update_ipc packet{};
    packet.action = APCAM_UPDATE_MAY_START;
    return update_exchange(packet) == -EALREADY;
}

static void send_update_page(int fd)
{
    APC_StringBuffer page;
    append_head(&page, "Gimbal update", page_style, nullptr);
    append_nav(&page, "/gimbal/update", nullptr);
    webroot.render(page, "gimbal-update.html", {});
    page.append("</body></html>");
    send_response(fd, 200, "OK", "text/html; charset=utf-8", page.data(), page.size(), nullptr);
}
