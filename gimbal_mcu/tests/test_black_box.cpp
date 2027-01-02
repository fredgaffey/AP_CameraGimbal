// The black box on the host: wraparound, resets in the middle of a record, damage, loss and words.
// run_black_box.sh also builds broken versions, each of which must fail here.
#include "../drivers/black_box.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

using namespace Gimbal;

#define CHECK(x) do { if (!(x)) { printf("line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

static Black_Box::Memory memory;
static Black_Box box;
static uint32_t now = 0xFFFFF000;  // the clock wraps during the test

static void add(int n)
{
    for (; n > 0; n--) {
        Fast_Record record{};
        record.gyro[0] = static_cast<int16_t>(now / 1000);
        box.add(now += 1000, record);
    }
}

static void event(uint8_t code)
{
    const float value[2] = {1.5f, -2.0f};
    box.event(now, code, 1, 2, 7, value, 2);
}

int main()
{
    memset(&memory, 0xA5, sizeof(memory));  // as after a power-up
    box.init(memory, true);
    Fast_Slot slot;
    Log_Event e;
    CHECK(!box.frozen() && !box.sample(0, slot) && !box.newest(slot) && !box.event(0, e));
    CHECK(box.oldest_event(60000) == box.next_event());

    // The sequence number wraps like the clock
    add(65536 + 100);
    CHECK(box.next_sample() == 100 && box.sample(99, slot) && slot.time_us == now);
    CHECK(box.sample(static_cast<uint16_t>(100 - Black_Box::SAMPLES), slot));
    CHECK(!box.sample(static_cast<uint16_t>(99 - Black_Box::SAMPLES), slot) && !box.sample(100, slot));

    // A burst keeps what was before the trigger, and the live sample goes on
    box.trigger();
    add(Black_Box::AFTER - 1);
    CHECK(!box.frozen());
    add(50);
    CHECK(box.frozen() && !box.previous() && box.missed() == 49);
    const uint16_t end = box.next_sample();
    CHECK(end == 100 + Black_Box::AFTER && box.sample(static_cast<uint16_t>(end - Black_Box::SAMPLES), slot));
    CHECK(box.newest(slot) && slot.time_us == now);
    box.release();
    add(1);
    CHECK(!box.frozen() && box.next_sample() == static_cast<uint16_t>(end + 50));
    box.hold_off(true);
    box.trigger();
    add(300);
    CHECK(!box.frozen());
    box.hold_off(false);

    // Lost events show as a gap, never as a wrong record
    for (int i = 0; i < Black_Box::EVENTS + 5; i++) event(static_cast<uint8_t>(i));
    CHECK(box.oldest_event(0) == 5 && !box.event(4, e) && box.event(5, e) && e.code == 5 && e.value[1] == -2.0f);

    // A reset in the middle of a record, and one damaged bit
    const uint16_t last = static_cast<uint16_t>(box.next_sample() - 1);
    memory.sample[(last + 1) % Black_Box::SAMPLES].record.gyro[0]++;      // half written, not announced
    memory.sample[(last - 3) % Black_Box::SAMPLES].record.accel[1] ^= 4;
    memory.event[10].bits ^= 1;
    box.init(memory, true);
    CHECK(box.frozen() && box.previous() && box.sample(last, slot));
    CHECK(!box.sample(static_cast<uint16_t>(last + 1 - Black_Box::SAMPLES), slot));
    CHECK(!box.sample(static_cast<uint16_t>(last - 3), slot) && !box.event(10, e) && box.event(11, e));
    event(99);
    CHECK(box.event(static_cast<uint16_t>(box.next_event() - 1), e) && e.start == 1);

    // Damaged control words, or a power-up, start empty
    memory.magic ^= 1;
    box.init(memory, true);
    CHECK(!box.frozen() && box.next_event() == 0);
    add(5);
    box.init(memory, false);
    CHECK(!box.frozen() && !box.sample(3, slot));

    // Words: every fault has some, they fit, and nothing repeats
    char text[50];
    for (int fault = 0; fault < 20; fault++) {
        e = {};
        e.code = APCAM_GMCU_EVENT_FAULT;
        e.detail = static_cast<uint8_t>(fault);
        CHECK(apcam_gmcu_event_text(e, text) == 2 && strlen(text) < 50);
        CHECK((fault < 19) == (strstr(text, "unknown") == nullptr));
    }
    for (int reason = 2; reason <= 14; reason++) {
        e.code = APCAM_GMCU_EVENT_REFUSED;
        e.detail = static_cast<uint8_t>(reason);
        CHECK(apcam_gmcu_event_text(e, text) == 5 && strlen(text) < 49 && !strstr(text, "unknown reason"));
    }
    e.code = APCAM_GMCU_EVENT_DEGRADED;
    e.detail = e.axis = 1;
    CHECK(apcam_gmcu_event_text(e, text) == 4 && !strcmp(text, "Gimbal: pitch motor stalled, power reduced"));
    apcam_gmcu_speaker speaker{};
    uint32_t ms = 0xFFFFFF00;
    CHECK(speaker.allow(e, ms) && !speaker.allow(e, ms + 9000) && speaker.allow(e, ms + 10001));
    int said = 0;
    for (int i = 0; i < 100; i++) {
        e.detail = static_cast<uint8_t>(i);
        said += speaker.allow(e, ms + 10100 + i) ? 1 : 0;
    }
    CHECK(said > 2 && said < 7);
    e.code = APCAM_GMCU_EVENT_FAULT;
    CHECK(speaker.allow(e, ms + 10300));
    puts("black box: ok");
}
