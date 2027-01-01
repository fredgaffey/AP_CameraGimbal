// The simulated gimbal behind sim.py: plant, the real stabiliser, the bench guard, the telemetry stream,
// and the margin calculation of tools/tune_axis.h for gains.py.
#include <algorithm>
#include <cmath>

#include "../drivers/pc_link.h"
#include "../sim/gimbal_plant.h"
#include "../tools/tune_axis.h"
#include "bench_guard.h"
#include "bench_stream.h"

using namespace Gimbal;

extern "C" {
struct Sim_Setup {  // all invented. Order roll, pitch, yaw
    double torque[3], inertia, friction, gyro_noise, arm_hz;
    float gains[19];
    uint32_t seed, gains_id;
    Bench_Limits limits;
};
struct Sim_Drive {  // what one DRIVE request carries
    float rate_rads[2];   // pitch, yaw
    float goal_rad[2];    // pitch, yaw, taken when goal_number changes
    uint32_t goal_number, signal_number;
    int32_t axis, kind;   // test signal: 1 sweep from f0 to f1, 2 constant, 3 one sine after the other
    float volts, f0, f1, seconds;
};
struct Sim_Base { double amplitude[3][4], hz[3][4], phase[3][4]; };  // sines per axis, in rad
struct Sim_Fault { double supply_v, extra_current, heat_cps, torque_gain, push_nm[3]; int32_t no_guard, count_shift, nan; };
}

struct Session {
    explicit Session(const Sim::Plant_Config &p) : plant(p) {}
    Sim::Gimbal_Plant plant;
    Stabiliser stabiliser{};
    std::vector<double> sines = Tune::sweep();
    Tune::Sine sine{1, 4000};
    size_t sine_number{};
    int sine_tick{};
    Bench_Guard guard{};
    Bench_Stream stream{};
    Sim_Drive drive{};
    Sim_Base base{};
    double torque[3]{};
    uint32_t goal{}, signal{}, signal_tick{}, gains_id{};
    uint64_t tick{};
    double heat{}, current[3]{};
    float limit_v{}, added_sum{};
    uint16_t sequence{};
    bool on{true};
};

static double wave(const Sim_Base &b, int axis, double t)
{
    double sum = 0, ramp = std::min(1.0, t / 2), soft = ramp * ramp * ramp * (10 - 15 * ramp + 6 * ramp * ramp);
    for (int k = 0; k < 4; k++) sum += b.amplitude[axis][k] * std::sin(2 * M_PI * b.hz[axis][k] * t + b.phase[axis][k]);
    return soft * sum;
}

static float test_signal(Session &s)
{
    const double t = (s.tick - s.signal_tick) / 4000.0;
    if (!s.drive.kind || t >= s.drive.seconds) return 0;
    if (s.drive.kind == 2) return s.drive.volts;
    if (s.drive.kind == 3) {
        if (s.sine_number >= s.sines.size()) return 0;
        if (s.sine_tick == 0) s.sine = Tune::Sine(s.sines[s.sine_number], 4000);
        return s.sine.volts(s.drive.volts);
    }
    const double k = std::log(s.drive.f1 / s.drive.f0) / s.drive.seconds;
    const double fade = std::min(1.0, std::min(t, s.drive.seconds - t) / 0.2);
    return static_cast<float>(s.drive.volts * fade * std::sin(2 * M_PI * s.drive.f0 * (std::exp(k * t) - 1) / k));
}

// The same sums as tests/bench_control.cpp, made in the gimbal at its full rate. One frame of 16 bytes per sine:
// arm resonances lie above what the 1 kHz stream can show.
static int follow_sine(Session &s, const Imu_Raw &raw, const float q_v[3], uint8_t *out)
{
    if (s.drive.kind != 3 || s.signal == 0 || s.sine_number >= s.sines.size()) return 0;
    const double hz = s.sines[s.sine_number];
    const int settle = 200, ticks = settle + static_cast<int>(std::ceil(std::max(3.0, 0.12 * hz)) / hz * 4000), a = s.drive.axis;
    const double rads = (a == ROLL ? -raw.gyro[2] : a == PITCH ? raw.gyro[0] : raw.gyro[1]) / 65.536 * M_PI / 180;
    s.sine.add((a == ROLL ? 1 : -1) * q_v[a], rads, s.sine_tick >= settle);
    if (++s.sine_tick < ticks) return 0;
    const auto p = s.sine.point();
    const float reply[4] = {static_cast<float>(hz), static_cast<float>(p.rads_per_v.real()), static_cast<float>(p.rads_per_v.imag()), static_cast<float>(a)};
    s.sine_tick = 0, s.sine_number++;
    return static_cast<int>(pc_link_reply(out, 100, 0, 0x77, reinterpret_cast<const uint8_t *>(reply), 16));
}

extern "C" {

double rig_margin(const double *points, int n, const float *l)
{
    std::vector<Tune::Point> axis;
    for (int i = 0; i < n; i++) axis.push_back({points[3 * i], {points[3 * i + 1], points[3 * i + 2]}});
    return Tune::least_margin(axis, {l[0], l[1], l[2], l[3], l[4], l[5]});
}
void rig_choose(const double *points, int n, float *l)
{
    std::vector<Tune::Point> axis;
    for (int i = 0; i < n; i++) axis.push_back({points[3 * i], {points[3 * i + 1], points[3 * i + 2]}});
    const Axis_Loop b = Tune::choose(axis, {l[0], l[1], l[2], l[3], l[4], l[5]});
    l[0] = b.kp, l[1] = b.ki, l[2] = b.kd, l[3] = b.angle, l[4] = b.gyro_hz, l[5] = b.notch_hz;
}

Session *rig_new(const Sim_Setup *c, const Sim_Base *base)
{
    Sim::Plant_Config p;
    for (int i = 0; i < 3; i++) {
        p.torque_nm_per_v[i] = c->torque[i];
        p.coulomb_nm[i] *= c->friction;
        for (auto *j : {&p.camera_inertia, &p.roll_frame_inertia, &p.yaw_frame_inertia}) (*j)[i] *= c->inertia;
    }
    p.gyro_noise_degs = c->gyro_noise;
    p.seed = c->seed;
    p.arm_hz = c->arm_hz;
    Session *s = new Session(p);
    std::copy(c->torque, c->torque + 3, s->torque);
    s->gains_id = c->gains_id;
    s->base = *base;
    s->limit_v = c->limits.volts;
    s->guard.start(c->limits);
    auto config = Sim::Gimbal_Plant::controller_config(4000);
    config.improvements = static_cast<uint8_t>(c->gains[0]);
    for (int i = 0; i < 3; i++) {
        const float *g = c->gains + 1 + 6 * i;
        config.loop[i] = {g[0], g[1], g[2], g[3], g[4], g[5]};
    }
    if (!s->stabiliser.init(config)) { delete s; return nullptr; }
    return s;
}
void rig_free(Session *s) { delete s; }

// Runs for ms milliseconds. Writes framed telemetry to out, the truth (camera and base rotation, row by
// row) per millisecond, and returns the number of bytes. stop is the guard's reason.
int rig_run(Session *s, int ms, const Sim_Drive *drive, const Sim_Fault *f, int heard, uint8_t *out, double *truth, int *stop)
{
    int used = 0;
    if (heard) s->guard.heard(), s->drive = *drive;
    for (int n = 0; n < ms * 4; n++) {
        const uint64_t now = ++s->tick * 250;
        Sim::Base_Motion pose;
        for (int i = 0; i < 3; i++) {
            pose.angle_rad[i] = wave(s->base, i, now * 1e-6);
            s->plant.config().torque_nm_per_v[i] = s->torque[i] * f->torque_gain;
        }
        s->plant.disturb({f->push_nm[0], f->push_nm[1], f->push_nm[2]});
        const auto &d = s->drive;
        if (d.goal_number != s->goal && s->stabiliser.command_angle(d.goal_rad[0], d.goal_rad[1])) s->goal = d.goal_number;
        if (d.signal_number != s->signal) s->signal = d.signal_number, s->signal_tick = static_cast<uint32_t>(s->tick), s->sine_number = 0, s->sine_tick = 0;
        Stabiliser_Input in{};
        in.time_us = now;
        in.imu = s->plant.imu();
        in.imu_valid = true;
        in.encoder = s->plant.encoder();
        in.encoder.count[YAW] = static_cast<uint16_t>((in.encoder.count[YAW] + f->count_shift) & 4095);
        in.enable = s->on;
        in.yaw_mode = Yaw_Mode::LOCK;
        in.rate_rads[PITCH] = d.rate_rads[0], in.rate_rads[YAW] = d.rate_rads[1];
        for (float &v : in.voltage_limit_v) v = s->limit_v;
        const float added = s->on ? test_signal(*s) : 0.0f;
        in.probe_v[d.axis] = added;
        Stabiliser_Output o;
        s->stabiliser.step(in, o);
        for (int i = 0; i < 3; i++) {
            float &q = o.q_v[i];
            q = s->on ? std::clamp(q, -s->limit_v, s->limit_v) : 0.0f;
            // One sense volt per ampere, 8 ohm, and back EMF. Invented.
            const double amps = std::fabs(q * f->torque_gain / 8.0) + (s->on ? f->extra_current : 0.0);
            s->current[i] += (amps - s->current[i]) * 0.1;
            s->heat += amps * amps * 8 / 30 / 4000;
        }
        s->heat += f->heat_cps / 4000;
        s->plant.step(o.q_v, pose);
        used += follow_sine(*s, in.imu, o.q_v, out + used);
        const bool full = s->stream.add(static_cast<uint32_t>(s->tick), in.imu.gyro, in.imu.accel, in.encoder.count, o.target_rad, o.q_v, added);
        if (full) {
            Bench_Header &h = s->stream.payload().header;
            h.state = static_cast<uint8_t>(s->on ? o.state : Stabiliser_State::OFF);
            h.stop = static_cast<uint8_t>(s->guard.reason());
            h.faults = o.faults;
            h.gains_id = s->gains_id;
            h.supply_mv = static_cast<uint16_t>(f->supply_v * 1000);
            h.temperature_raw = static_cast<int16_t>((35 + s->heat - 25) * 132.48);
            for (int i = 0; i < 3; i++) h.current[i] = static_cast<uint16_t>(s->current[i] * 4096 / 3.3);
            h.control_us = 120;
            used += static_cast<int>(pc_link_reply(out + used, 1000, s->sequence++, 0x73,
                                                   reinterpret_cast<const uint8_t *>(&s->stream.payload()), 192));
        }
        if (n % 4 == 3) {
            Bench_Sample g{static_cast<float>(f->supply_v), static_cast<float>(35 + s->heat), {}, {}, {}};
            for (int i = 0; i < 3; i++) {
                g.current[i] = static_cast<float>(s->current[i]);
                g.rate_rads[i] = f->nan ? NAN : static_cast<float>(in.imu.gyro[i] / 65.536 * M_PI / 180);
                // From the raw count: the stabiliser holds on to its last good angle after a jump.
                const int moved = ((in.encoder.count[i] - Sim::Gimbal_Plant::NEUTRAL[i] + 6144) & 4095) - 2048;
                g.joint_rad[i] = static_cast<float>((i == ROLL ? -moved : moved) * M_PI / 2048);
            }
            if (!s->guard.step(g) && !f->no_guard) s->on = false;
            const auto e = s->plant.camera();
            const double a[6] = {e.roll_rad, e.pitch_rad, e.yaw_rad, pose.angle_rad[0], pose.angle_rad[1], pose.angle_rad[2]};
            std::copy(a, a + 6, truth);
            truth += 6;
        }
    }
    *stop = static_cast<int>(s->guard.reason());
    return used;
}
int rig_motors_on(const Session *s) { return s->on; }
}
