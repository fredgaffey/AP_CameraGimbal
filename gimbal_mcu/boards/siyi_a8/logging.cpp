#include "logging.h"

#include <string.h>

#include "control.h"
#include "drivers/black_box.h"
#include "retained.h"

namespace Siyi_A8 {

using namespace Gimbal;

namespace {

constexpr Encoder ENCODER_OF[AXIS_COUNT] = {ENCODER_ROLL, ENCODER_PITCH, ENCODER_YAW};
constexpr uint32_t REQUEST_US = 3000000;   // the camera asks once a second
constexpr uint32_t BYTES_PER_S = 11000;    // of 23040. The rest stays free for bursts of the camera's own traffic
constexpr uint32_t STREAM_US = 1000000;
constexpr uint32_t COMMAND_US = 1000000;   // an unchanged kind of command is logged this often

__attribute__((section(".noinit"))) Black_Box::Memory memory;
Black_Box box;

// Control only
int32_t gyro_sum[3];
float demand_sum[3];
uint32_t passes;
float last_demand_v[3];
Output before;
uint32_t sensors_before, trip_before, command_us, refused_us;
Command command_before;
Command_Result refusal_before;
Stabiliser_State stabiliser_before;
bool horizon_before;

// From control to the main loop. Control fills it only while it is not ready.
apcam_gmcu_log_loop loops;
volatile bool loops_wanted, loops_ready;

// Main loop only
apcam_gmcu_log_request request;
uint64_t frozen_us, request_us, slow_us, fast_us, loop_us, credit_us;
uint32_t credit;
uint16_t event_sent, event_said, burst_next, kind_sequence[2];
uint32_t events_lost, burst_lost, events_sent_us;
bool asked, burst_started;
Protocol::Status status;
uint8_t links_before[APCAM_GMCU_LINKS];
bool latched_before;
apcam_gmcu_speaker speaker;
struct {
    apcam_gmcu_log_header header;
    apcam_gmcu_log_fast record[3];
} fast;

volatile uint32_t usb_read_ticks;

// USB interrupt. The main loop only reads stream_ticks
volatile uint32_t stream_ticks;  // of the last request, 0 before the first
uint16_t stream_next;
uint16_t stream_lost;

bool within(uint32_t ticks, uint32_t us)
{
    return ticks != 0 && tick_count() - ticks < us / clock_state.tick_us;
}

void largest_currents(const Adc_Frame &adc, uint16_t out[3])
{
    for (uint8_t i = 0; i < CURRENT_COUNT; i++) {  // which motor each one belongs to is unknown
        const uint16_t so_far = i % 3 == 0 ? uint16_t{0} : out[i / 3];
        out[i / 3] = adc.current_raw[i] > so_far ? adc.current_raw[i] : so_far;
    }
}

void main_event(uint8_t code, uint8_t detail, uint8_t axis, uint32_t bits, const float *value, uint8_t values)
{
    const uint32_t mask = hold_control();
    box.event(static_cast<uint32_t>(time_us()), code, detail, axis, bits, value, values);
    unmask_shared(mask);
}

int16_t scaled(float value, float scale)
{
    const float x = value * scale;
    return x > 32767.0f ? 32767 : x > -32768.0f ? static_cast<int16_t>(x) : int16_t{-32768};  // also for NaN
}

void log_fault(uint32_t now, const Sensor_Frame &frame, const Output &output, const Pointing_Status &pose)
{
    const uint8_t primary = static_cast<uint8_t>(output.primary_fault);
    const Adc_Frame &adc = adc_latest();
    const float all[] = {adc.supply_v, static_cast<float>(frame.temperature_raw) / 132.48f + 25.0f,
                         static_cast<float>(control_overruns()), static_cast<float>(sensors_timeouts())};
    box.event(now, APCAM_GMCU_EVENT_FAULT, primary, 0, output.fault_bits, all, 4);
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const float one[] = {pose.rate_rads[i], before.setpoint_rad[i], last_demand_v[i], pose.angle_rad[i]};
        box.event(now, APCAM_GMCU_EVENT_FAULT_AXIS, primary, i, frame.encoder_raw[ENCODER_OF[i]], one, 4);
    }
}

void log_command(uint32_t now, const Output &output, const Command &command)
{
    const float *value = command.mode == Mode::RATE ? command.rate_rads : command.angle_rad;
    const uint32_t bits = command.axes | static_cast<uint32_t>(command.earth_axes) << 8;
    const uint8_t source = static_cast<uint8_t>(command.source);
    if (output.command_result != Command_Result::ACCEPTED) {
        if (output.command_result != refusal_before || now - refused_us >= COMMAND_US) {
            refusal_before = output.command_result;
            refused_us = now;
            box.event(now, APCAM_GMCU_EVENT_REFUSED, static_cast<uint8_t>(output.command_result), source, bits, value, 3);
        }
        return;
    }
    refusal_before = Command_Result::NONE;
    const bool same = command.mode == command_before.mode && command.source == command_before.source &&
                      command.axes == command_before.axes && command.earth_axes == command_before.earth_axes;
    if (!same || now - command_us >= COMMAND_US) {
        command_before = command;
        command_us = now;
        box.event(now, APCAM_GMCU_EVENT_COMMAND, static_cast<uint8_t>(command.mode), source, bits, value, 3);
    }
}

void log_changes(uint32_t now, const Sensor_Frame &frame, const Output &output, const Pointing_Status &pose)
{
    if ((output.fault_bits & ~before.fault_bits) != 0) {
        log_fault(now, frame, output, pose);
        box.trigger();
    }
    if (pose.sensor_faults != sensors_before) {
        sensors_before = pose.sensor_faults;
        box.event(now, APCAM_GMCU_EVENT_SENSOR, 0, 0, sensors_before, nullptr, 0);
        box.trigger();
    }
    if (motor_trip() != trip_before) {
        trip_before = motor_trip();
        const float supply = adc_latest().supply_v;
        box.event(now, APCAM_GMCU_EVENT_TRIP, 0, 0, trip_before, &supply, 1);
        box.trigger();
    }
    if (output.state != before.state) {
        const float reason = static_cast<float>(output.stop_reason);
        box.event(now, APCAM_GMCU_EVENT_STATE, static_cast<uint8_t>(output.state), 0,
                  static_cast<uint32_t>(before.state), &reason, 1);
        if (before.state == State::ACTIVE) {
            box.trigger();
        }
    }
    if (output.lease_source != before.lease_source) {
        box.event(now, APCAM_GMCU_EVENT_OWNER, static_cast<uint8_t>(output.lease_source), 0,
                  static_cast<uint32_t>(before.lease_source), nullptr, 0);
    }
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        // An axis that stops being driven has not recovered.
        if (output.degraded_reason[i] != before.degraded_reason[i] && output.state == State::ACTIVE) {
            const float one[] = {pose.rate_rads[i], output.setpoint_rad[i], last_demand_v[i], pose.angle_rad[i]};
            box.event(now, APCAM_GMCU_EVENT_DEGRADED, static_cast<uint8_t>(output.degraded_reason[i]), i,
                      frame.encoder_raw[ENCODER_OF[i]], one, 4);
            box.trigger();
        }
    }
    if (pose.state != stabiliser_before) {
        box.event(now, APCAM_GMCU_EVENT_STABILISER, static_cast<uint8_t>(pose.state), 0,
                  static_cast<uint32_t>(stabiliser_before), nullptr, 0);
        stabiliser_before = pose.state;
    }
    if (pose.horizon_degraded != horizon_before) {
        horizon_before = pose.horizon_degraded;
        box.event(now, APCAM_GMCU_EVENT_HORIZON, horizon_before ? 1 : 0, 0, 0, pose.angle_rad, 3);
    }
    before = output;
}

void fill_loops(const Stabiliser &stabiliser)
{
    for (uint8_t i = 0; i < AXIS_COUNT; i++) {
        const Stock_Pid &angle = stabiliser.angle_loop(i), &rate = stabiliser.rate_loop(i);
        loops.angle_error[i] = angle.error();
        loops.angle_integral[i] = angle.integral();
        loops.rate_target[i] = angle.output();
        loops.rate_error[i] = rate.error();
        loops.rate_integral[i] = rate.integral();
        loops.demand_v[i] = rate.output();
    }
}

apcam_gmcu_log_header header(uint8_t kind, uint16_t sequence, uint32_t time)
{
    return {APCAM_GMCU_LOG_LAYOUT, kind, 1, 0, sequence, 1, time, static_cast<uint32_t>(time_us())};
}

template <typename Record>
size_t pack(uint8_t *out, const apcam_gmcu_log_header &head, const Record *record, size_t count)
{
    memcpy(out, &head, sizeof(head));
    memcpy(out + sizeof(head), record, count * sizeof(Record));
    return sizeof(head) + count * sizeof(Record);
}

// Whole records from one ring, in order, for the camera and for USB.
size_t pack_events(uint8_t *out, uint16_t from, uint16_t &next)
{
    Log_Event event[3];
    apcam_gmcu_log_header head = header(APCAM_GMCU_LOG_EVENT, from, 0);
    head.count = 0;
    const uint16_t end = box.next_event();
    for (next = from; next != end && head.count < 3; next++) {
        if (box.event(next, event[head.count])) {
            head.count++;
        } else if (head.count != 0) {
            break;
        }
    }
    head.sequence = head.count != 0 ? event[0].sequence : next;
    head.time_us = head.count != 0 ? event[0].time_us : head.sent_us;
    return pack(out, head, event, head.count);
}

size_t pack_samples(uint8_t *out, uint16_t from, uint16_t &next)
{
    Fast_Slot slot;
    Fast_Record record[3];
    apcam_gmcu_log_header head = header(APCAM_GMCU_LOG_FAST, from, 0);
    head.count = 0;
    const uint16_t end = box.next_sample();
    for (next = from; next != end && head.count < 3; next++) {
        if (box.sample(next, slot)) {
            if (head.count == 0) {
                head.sequence = next;
                head.time_us = slot.time_us;
            }
            record[head.count++] = slot.record;
        } else if (head.count != 0) {
            break;
        }
    }
    head.sequence = head.count != 0 ? head.sequence : next;
    return pack(out, head, record, head.count);
}

size_t next_events(uint8_t *out)
{
    const uint16_t from = box.oldest_event(event_sent);
    events_lost += static_cast<uint16_t>(from - event_sent);
    event_sent = from;
    return from == box.next_event() ? 0 : pack_events(out, from, event_sent);
}

size_t next_burst(uint8_t *out)
{
    if (!box.frozen()) {
        return 0;
    }
    const uint16_t end = box.next_sample();
    if (!burst_started) {
        burst_started = true;
        burst_next = static_cast<uint16_t>(end - Black_Box::SAMPLES);
    }
    const bool previous = box.previous();
    const size_t size = pack_samples(out, burst_next, burst_next);
    out[offsetof(apcam_gmcu_log_header, flags)] =
        static_cast<uint8_t>(APCAM_GMCU_LOG_BURST | (previous ? APCAM_GMCU_LOG_PREVIOUS : 0));
    if (burst_next == end) {
        burst_started = false;
        box.release();
    }
    return out[offsetof(apcam_gmcu_log_header, count)] != 0 ? size : 0;
}

void collect_fast(uint64_t now_us)
{
    if (request.fast_hz == 0 || fast.header.count >= 3 || now_us - fast_us < 1000000U / request.fast_hz) {
        return;
    }
    Fast_Slot slot;
    if (!box.newest(slot)) {
        return;  // control was writing it. The next pass gets it
    }
    fast_us = now_us - fast_us < 100000 ? fast_us + 1000000U / request.fast_hz : now_us;
    uint8_t &count = fast.header.count;
    if (count == 0) {
        fast.header = header(APCAM_GMCU_LOG_FAST, slot.sequence, slot.time_us);
        fast.header.count = 0;
    } else {
        const uint16_t step = static_cast<uint16_t>(slot.sequence - fast.header.sequence);
        if (step == 0 || (count == 2 && step != 2 * fast.header.step)) {
            // Times must follow from the header, so an uneven one starts a new frame.
            fast.header = header(APCAM_GMCU_LOG_FAST, slot.sequence, slot.time_us);
            count = 0;
        } else if (count == 1) {
            fast.header.step = step;
        }
    }
    fast.record[count++] = slot.record;
}

size_t next_slow(uint8_t *out, uint64_t now_us)
{
    if (now_us - slow_us < 1000000) {
        return 0;
    }
    slow_us = now_us;
    const Adc_Frame &adc = adc_latest();
    const Tick_Timing timing = tick_timing();
    const Port_Counters &camera = uart_counters(PORT_CAMERA), &external = uart_counters(PORT_EXTERNAL);
    apcam_gmcu_log_slow slow{};
    const uint32_t mask = hold_control();
    slow.state = static_cast<uint8_t>(before.state);
    slow.owner = static_cast<uint8_t>(before.lease_source);
    slow.stop_reason = static_cast<uint8_t>(before.stop_reason);
    slow.stabiliser = static_cast<uint8_t>(stabiliser_before);
    slow.degraded_axes = before.degraded_axes;
    slow.limited_axes = before.saturated_axes;
    slow.faults = before.fault_bits;
    slow.sensor_faults = sensors_before;
    unmask_shared(mask);
    slow.mount = static_cast<uint8_t>(status.mounting);
    slow.health = status.health;
    memcpy(slow.link_health, status.link_health, sizeof(slow.link_health));
    slow.overruns = control_overruns();
    slow.sensor_timeouts = sensors_timeouts();
    slow.sensor_rejected = sensors_rejected();
    slow.events_lost = events_lost;
    slow.burst_lost = burst_lost;
    slow.supply_mv = static_cast<uint16_t>(scaled(adc.supply_v, 1000.0f));
    largest_currents(adc, slow.current_raw);
    slow.temperature_raw = sensors_latest().temperature_raw;
    slow.control_us = timing.control_done_us;
    slow.tick_late_cycles = timing.tick_late_cycles;
    slow.main_gap_us = timing.main_gap_us;
    slow.camera_frames = link_frames(PORT_CAMERA);
    slow.external_frames = link_frames(PORT_EXTERNAL);
    slow.camera_errors = camera.line_errors + camera.receive_overflows;
    slow.external_errors = external.line_errors + external.receive_overflows;
    return pack(out, header(APCAM_GMCU_LOG_SLOW, kind_sequence[1]++, static_cast<uint32_t>(now_us)), &slow, 1);
}

size_t next_loops(uint8_t *out, uint64_t now_us)
{
    if (request.loop_hz == 0) {
        return 0;
    }
    if (loops_ready) {
        const size_t size = pack(out, header(APCAM_GMCU_LOG_LOOP, kind_sequence[0]++, static_cast<uint32_t>(loop_us)), &loops, 1);
        loops_ready = false;
        return size;
    }
    if (!loops_wanted && now_us - loop_us >= 1000000U / request.loop_hz) {
        loop_us = now_us;
        loops_wanted = true;
    }
    return 0;
}

}  // namespace

void log_init()
{
    const bool warm = retained.warm_boot != 0;
    box.init(memory, warm);
    main_event(APCAM_GMCU_EVENT_START, warm ? 1 : 0, 0, retained.reset_flags, nullptr, 0);
    const uint8_t crashes = static_cast<uint8_t>(retained.fault_count);
    if (warm && crashes != memory.crashes) {
        main_event(APCAM_GMCU_EVENT_CRASH, 0, 0, retained.fault.cause, nullptr, 0);
        main_event(APCAM_GMCU_EVENT_CRASH, 1, 0, retained.fault.pc, nullptr, 0);
        main_event(APCAM_GMCU_EVENT_CRASH, 2, 0, retained.fault.lr, nullptr, 0);
    }
    memory.crashes = crashes;
    event_sent = event_said = box.oldest_event(static_cast<uint16_t>(box.next_event() - Black_Box::EVENTS - 1));
}

void log_tick(const Sensor_Frame &frame, const Output &output)
{
    for (uint8_t i = 0; i < 3; i++) {
        gyro_sum[i] += frame.gyro_raw[i];
        demand_sum[i] += output.axis[i].voltage_v;
    }
    passes++;
}

void log_control(uint64_t now_us, const Sensor_Frame &frame, const Pointing &pointing, const Output &output,
                 const Command *answered)
{
    const uint32_t now = static_cast<uint32_t>(now_us);
    const float share = 1.0f / static_cast<float>(passes);
    const Pointing_Status &pose = pointing.status();
    Fast_Record record;
    for (uint8_t i = 0; i < 3; i++) {
        record.gyro[i] = static_cast<int16_t>(gyro_sum[i] / static_cast<int32_t>(passes));
        record.accel[i] = frame.accel_raw[i];
        record.count[i] = frame.encoder_raw[ENCODER_OF[i]];
        record.target[i] = scaled(output.setpoint_rad[i], 10000.0f);
        record.demand_mv[i] = scaled(demand_sum[i], 1000.0f * share);
        gyro_sum[i] = 0;
    }
    record.added_mv = 0;
    passes = 0;
    box.add(now, record);
    if (answered != nullptr) {
        log_command(now, output, *answered);
    }
    log_changes(now, frame, output, pose);
    for (uint8_t i = 0; i < 3; i++) {
        last_demand_v[i] = demand_sum[i] * share;
        demand_sum[i] = 0.0f;
    }
    if (loops_wanted && !loops_ready) {
        fill_loops(pointing.stabiliser());
        loops_wanted = false;
        loops_ready = true;
    }
}

void log_setting(uint8_t index, float value, uint8_t result)
{
    main_event(APCAM_GMCU_EVENT_SETTING, result, index, 0, &value, 1);
}

void log_poll(uint64_t now_us, Protocol::Link &link, Protocol::Status (*status_now)(uint64_t))
{
    static uint64_t status_us;
    if (now_us - status_us >= 100000) {
        status_us = now_us;
        status = status_now(now_us);
        if (memcmp(links_before, status.link_health, sizeof(links_before)) != 0) {
            memcpy(links_before, status.link_health, sizeof(links_before));
            uint32_t bits;
            memcpy(&bits, links_before, sizeof(bits));
            main_event(APCAM_GMCU_EVENT_HEALTH, status.health, 0, bits, nullptr, 0);
        }
        if (status.motors_latched != latched_before) {
            latched_before = status.motors_latched;
            if (latched_before) {
                main_event(APCAM_GMCU_EVENT_LATCHED, 0, 0, 0, nullptr, 0);
            }
        }
    }
    const bool streaming = within(stream_ticks, STREAM_US);
    box.hold_off(streaming || within(usb_read_ticks, 100000));
    if (!box.frozen() || box.previous() || asked) {
        frozen_us = now_us;
    }
    // Nobody takes the burst: a newer one is worth more. A stream needs the ring at once.
    if (box.frozen() && (streaming || now_us - frozen_us > 10000000)) {
        burst_started = false;
        box.release();
    }

    apcam_gmcu_log_request next;
    if (link.take_log_request(next)) {
        next.fast_hz = next.fast_hz < 200 ? next.fast_hz : 200;
        next.loop_hz = next.loop_hz < 100 ? next.loop_hz : 100;
        if ((next.flags & APCAM_GMCU_LOG_KNOWN) == 0) {
            event_sent = box.oldest_event(static_cast<uint16_t>(box.next_event() - Black_Box::EVENTS - 1));
        } else if (static_cast<uint16_t>(event_sent - next.next_event) <= Black_Box::EVENTS &&
                   static_cast<uint32_t>(now_us) - events_sent_us > 300000) {
            event_sent = next.next_event;  // what it has not got is sent again
        }
        request = next;
        request_us = now_us;
        asked = true;
    }
    if (asked && now_us - request_us >= REQUEST_US) {
        asked = false;
        request = {};
    }

    // Words for the pilot over the external connector, if the camera does not say them.
    const uint16_t from = box.oldest_event(event_said);
    if (from != box.next_event()) {
        Log_Event event;
        char text[50];
        event_said = static_cast<uint16_t>(from + 1);
        if (box.event(from, event) && (request.flags & APCAM_GMCU_LOG_SPEAKS) == 0) {
            const int severity = apcam_gmcu_event_text(event, text);
            if (severity >= 0 && speaker.allow(event, static_cast<uint32_t>(now_us / 1000))) {
                link.say(static_cast<uint8_t>(severity), text, now_us);
            }
        }
    }
}

size_t log_frame(uint8_t *out, size_t capacity, Protocol::Link &link, uint64_t now_us)
{
    if (!asked) {
        return 0;
    }
    const uint64_t passed = now_us - credit_us;
    credit_us = now_us;
    credit += static_cast<uint32_t>((passed < 100000 ? passed : 100000) * BYTES_PER_S / 1000);
    credit = credit < 250000 ? credit : 250000;  // thousandths of a byte
    collect_fast(now_us);
    if (credit < 125000) {
        return 0;
    }
    uint8_t payload[APCAM_GMCU_LOG_PAYLOAD];
    size_t size = next_events(payload);
    if (size != 0) {
        events_sent_us = static_cast<uint32_t>(now_us);
    } else if ((size = next_slow(payload, now_us)) == 0 && fast.header.count >= 3) {
        fast.header.sent_us = static_cast<uint32_t>(now_us);
        size = pack(payload, fast.header, fast.record, 3);
        fast.header.count = 0;
    }
    if (size == 0 && (size = next_loops(payload, now_us)) == 0) {
        size = next_burst(payload);
    }
    const size_t framed = size != 0 ? link.log_frame(out, capacity, payload, size) : 0;
    credit -= static_cast<uint32_t>(framed * 1000);
    return framed;
}

void log_stream_want()
{
    if (!within(stream_ticks, STREAM_US)) {
        stream_next = box.next_sample();
        stream_lost = 0;
    }
    stream_ticks = tick_count() | 1;
}

bool log_stream_ready(apcam_gmcu_bench &out)
{
    const uint16_t ready = static_cast<uint16_t>(box.next_sample() - stream_next);
    if (!within(stream_ticks, STREAM_US) || ready < 5) {
        return false;
    }
    if (ready > Black_Box::SAMPLES - 8) {  // the computer did not read for a while
        stream_lost = static_cast<uint16_t>(stream_lost + ready - 5);
        stream_next = static_cast<uint16_t>(stream_next + ready - 5);
    }
    Fast_Slot slot;
    for (uint8_t i = 0; i < 5; i++) {
        if (!box.sample(static_cast<uint16_t>(stream_next + i), slot)) {
            stream_next = static_cast<uint16_t>(stream_next + i + 1);
            stream_lost = static_cast<uint16_t>(stream_lost + i + 1);
            return false;
        }
        if (i == 0) {
            out.tick = tick_count() - (static_cast<uint32_t>(time_us()) - slot.time_us) / clock_state.tick_us;
        }
        out.record[i] = slot.record;
    }
    const Controller_Status now = integration_status();
    const Adc_Frame &adc = adc_latest();
    out.layout = 1;
    out.records = 5;
    out.state = now.state;
    out.stop = 0;
    out.faults = now.fault_bits;
    out.gains_id = 0;
    out.supply_mv = static_cast<uint16_t>(scaled(adc.supply_v, 1000.0f));
    out.temperature_raw = sensors_latest().temperature_raw;
    largest_currents(adc, out.current);
    out.control_us = tick_timing().control_done_us;
    out.late = static_cast<uint16_t>(control_overruns());
    out.dropped = stream_lost;
    return true;
}

// A frame that the queue refused is offered again.
void log_stream_sent(bool taken)
{
    stream_next = static_cast<uint16_t>(stream_next + (taken ? 5 : 0));
}

uint8_t log_read(uint8_t kind, uint16_t from, uint8_t payload[APCAM_GMCU_LOG_PAYLOAD])
{
    uint16_t next;
    if (kind == APCAM_GMCU_LOG_EVENT) {
        return static_cast<uint8_t>(pack_events(payload, box.oldest_event(from), next));
    }
    usb_read_ticks = tick_count() | 1;
    const uint16_t end = box.next_sample();
    if (static_cast<uint16_t>(end - from) > Black_Box::SAMPLES - 4) {
        from = static_cast<uint16_t>(end - Black_Box::SAMPLES + 4);  // the oldest may be overwritten meanwhile
    }
    return static_cast<uint8_t>(pack_samples(payload, from, next));
}

}  // namespace Siyi_A8
