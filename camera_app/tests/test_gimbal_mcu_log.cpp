// Feeds log messages of the gimbal MCU to the camera side and writes a real .BIN from them.
#include "camera_app/gimbal_mcu_log.h"
#include "camera_app/config.h"
#undef NDEBUG
#include <assert.h>
#include <unistd.h>
#include <vector>
void ca_log(const char *format, ...) { (void)format; }

static apcam_gmcu_log_request asked;
static int asks;
static int send(void *, uint8_t command, const uint8_t *p, size_t length)
{
    assert(command == APCAM_GMCU_LOG && length == sizeof(asked));
    memcpy(&asked, p, length);
    asks++;
    return 0;
}
template <typename Record> static std::vector<uint8_t> frame(uint8_t kind, uint16_t sequence, uint32_t time, uint32_t sent,
                                                            std::vector<Record> records, uint8_t flags = 0)
{
    const apcam_gmcu_log_header head = {1, kind, (uint8_t)records.size(), flags, sequence, 10, time, sent};
    std::vector<uint8_t> out(sizeof(head) + records.size() * sizeof(Record));
    memcpy(out.data(), &head, sizeof(head));
    memcpy(out.data() + sizeof(head), records.data(), records.size() * sizeof(Record));
    return out;
}
static apcam_gmcu_log_event event(uint16_t sequence, uint8_t code, uint8_t detail, uint32_t time, uint8_t axis = 0)
{
    apcam_gmcu_log_event e = {time, sequence, 0, code, detail, axis, 0, 0, {12.5f, 30, 0, 0}};
    e.check = apcam_gmcu_event_check(e);
    return e;
}

int main(int argc, char **argv)
{
    assert(argc == 2);
    ca_gimbal_mcu_log log;
    uint64_t now = ca_binlog_time_us();
    const uint32_t mcu = 0xFFFFFFF0U - (uint32_t)now;  // the MCU's clock wraps right after the first message
    auto give = [&](const std::vector<uint8_t> &p) { log.receive(p.data(), p.size(), now, ca_binlog_emit); };
    auto clock = [&] { return (uint32_t)now + mcu; };
    uint8_t severity;
    char text[50];

    // Without a card the messages still come, and nothing waits
    log.update(now, false, false, true, send, nullptr);
    assert(asks == 0);
    log.update(now, true, false, true, send, nullptr);
    assert(asks == 1 && asked.fast_hz == 0 && asked.flags == APCAM_GMCU_LOG_SPEAKS);
    give(frame<apcam_gmcu_log_event>(0, 65534, clock(), clock(), {event(65534, APCAM_GMCU_EVENT_STATE, 3, clock())}));
    assert(log.take_text(severity, text) && severity == 6 && !strcmp(text, "Gimbal: motors on") && !log.take_text(severity, text));

    ca_config config;
    ca_config_defaults(&config);
    assert(ca_binlog_init(argv[1]) == 0 && ca_binlog_start(&config));
    now += 1000001;
    log.update(now, true, true, true, send, nullptr);
    assert(asks == 2 && asked.fast_hz == 100 && asked.next_event == 65535 && (asked.flags & APCAM_GMCU_LOG_KNOWN));
    log.update(now + 1000, true, true, true, send, nullptr);
    assert(asks == 2);

    // Sequence wraps, a frame comes twice, one record is damaged, two are lost
    auto fault = frame<apcam_gmcu_log_event>(0, 65535, clock(), clock(), {event(65535, APCAM_GMCU_EVENT_FAULT, 14, clock() - 5000),
                                                                      event(0, APCAM_GMCU_EVENT_DEGRADED, 1, clock(), 1)});
    give(fault);
    give(fault);
    assert(log.take_text(severity, text) && severity == 2 && !strcmp(text, "Gimbal: stopped, motor stalled"));
    assert(log.take_text(severity, text) && severity == 4 && !log.take_text(severity, text));
    auto damaged = event(1, APCAM_GMCU_EVENT_FAULT, 3, clock());
    damaged.bits ^= 1;
    give(frame<apcam_gmcu_log_event>(0, 1, clock(), clock(), {damaged}));
    assert(!log.take_text(severity, text) && log.lost() == 0);
    give(frame<apcam_gmcu_log_event>(0, 3, clock(), clock(), {event(3, APCAM_GMCU_EVENT_STATE, 2, clock())}));
    assert(log.lost() == 2);

    apcam_gmcu_log_fast f{};
    f.gyro[0] = 6554; f.accel[2] = 4096; f.count[1] = 1024; f.target[1] = 15708; f.demand_mv[2] = -1500;
    give(frame<apcam_gmcu_log_fast>(APCAM_GMCU_LOG_FAST, 5, clock() - 30000, clock(), {f, f, f}));
    now += 20000;  // this one was held up. It must not shift the clock
    auto late = frame<apcam_gmcu_log_fast>(APCAM_GMCU_LOG_FAST, 9, clock() - 20000, clock() - 20000, {f});
    give(late);
    for (size_t n = 0; n < late.size(); n++) log.receive(late.data(), n, now, ca_binlog_emit);  // cut off: nothing
    late[0] = 2;
    give(late);
    apcam_gmcu_log_slow s{};
    s.supply_mv = 12345; s.control_us = 126;
    give(frame<apcam_gmcu_log_slow>(APCAM_GMCU_LOG_SLOW, 0, clock(), clock(), {s}));
    apcam_gmcu_log_loop l{};
    l.demand_v[1] = 2;
    give(frame<apcam_gmcu_log_loop>(APCAM_GMCU_LOG_LOOP, 0, clock(), clock(), {l}));
    ca_binlog_close();
    log.restarted();
    now += 1000001;
    log.update(now, true, true, false, send, nullptr);
    assert(asked.flags == 0);
    return 0;
}
