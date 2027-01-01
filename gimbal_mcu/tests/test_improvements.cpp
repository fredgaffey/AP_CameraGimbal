// What goes beyond stock: each improvement alone, with empty, wrong and missing data, and its bounds.
#include <cstring>

#include "../tools/tune_axis.h"
#include "check.h"
#include "stabiliser_rig.h"

unsigned Test::failures;
const char *Test::requirement = "";
const char *Test::test_case = "";

using namespace Gimbal;
using namespace Test;

namespace {

Loop flying(uint8_t improvements, std::function<Sim::Base_Motion(double)> base = nullptr, const Sim::Plant_Config &plant = {})
{
    Loop l(plant, std::move(base));
    Stabiliser_Config c = Sim::Gimbal_Plant::controller_config(4000);
    c.improvements = improvements;
    l.stabiliser.init(c);
    return l;
}

void smooth_target()
{
    bool passed = false;
    float fastest = 0, hardest = 0, sharpest = 0, late = 0;
    for (const float goal : {0.02f, 0.1f, 0.3f, 1.0f, -2.0f}) {
        Smooth_Target m;
        float at = 0, speed = 0, accel = 0;
        for (int n = 0; n < 2500; n++) {
            at = m.to_goal(at, goal, 0, 1.3f, 0.002f);
            passed |= fabsf(at) > fabsf(goal) + 2e-4f;
            const float a = (m.speed_rads() - speed) / 0.002f;
            fastest = fmaxf(fastest, fabsf(m.speed_rads()));
            hardest = fmaxf(hardest, fabsf(a));
            if (at != goal) sharpest = fmaxf(sharpest, fabsf(a - accel) / 0.002f);
            speed = m.speed_rads(), accel = a;
        }
        late = fmaxf(late, fabsf(at - goal));
    }
    no("a target never passes its goal", passed);
    near("it arrives", late, 0, 1e-6);
    yes("within its speed", fastest <= 1.3001f);
    yes("within its acceleration, 250 deg/s^2", hardest <= 4.37f);
    yes("within its jerk, 3000 deg/s^3", sharpest <= 54.0f);
    Smooth_Target m;
    float at = 0;
    for (int n = 0; n < 3000; n++) at = m.at_rate(at, 1.3f, -1, 1, 0.002f);
    near("a rate stops at the end of travel", at, 1, 0.003);
}

void goal_stream()
{
    std::mt19937 random(5);
    std::uniform_real_distribution<float> jitter(0, 0.02f);
    Goal_Stream s;
    s.command(0.5f, 1000000);
    near("one command is a goal at rest", s.goal(1900000), 0.5, 0);
    s.reset();
    double worst = 0, next = 0;
    for (int n = 0; n < 4000; n++) {
        const double t = 1 + 0.001 * n;
        if (t >= next) {
            s.command(static_cast<float>(0.5 * t), static_cast<uint64_t>(t * 1e6));
            next = t + 0.04 + static_cast<double>(jitter(random));
        }
        if (n > 1500) worst = std::max(worst, std::fabs(static_cast<double>(s.goal(static_cast<uint64_t>(t * 1e6))) - 0.5 * t));
    }
    yes("a ramp of jittered commands is followed between them, within 0.5 degrees", worst < 0.5 * DEG);
    const double held = static_cast<double>(s.goal(5100000));
    near("it stops when the commands stop", static_cast<double>(s.goal(9000000)), held, 1e-6);
    yes("soon after the last one", std::fabs(held - 2.5) < 0.06);
}

struct Followed {
    double turned, trust, worst;
};

// A vehicle that turns at 1 rad/s from 1 to 3 s, 0.2 s after its target, heard with the given factor.
Followed follow(float factor, float stale_after = 1e9f, int turns = 1)
{
    Foresight f;
    Followed r{};
    for (int k = 0; k < turns; k++) {
        r.turned = r.worst = 0;
        for (int n = 0; n < 2000; n++) {
            const float t = 0.002f * static_cast<float>(n);
            const uint64_t now = 1000000U + static_cast<uint64_t>(k * 2000 + n) * 2000U;
            const float target = t > 1 && t < 3 ? 1.0f : 0.0f, real = t > 1.2f && t < 3.2f ? 1.0f : 0.0f;
            static uint64_t sent;
            if (t < stale_after && n % 10 == 0) sent = now;
            const float out = f.step(now, {sent, factor * target, true}, real, 0.002f);
            r.turned += static_cast<double>(out - real) * 0.002;  // camera ahead of the vehicle, rad
            r.worst = std::max(r.worst, std::fabs(r.turned));
        }
    }
    r.trust = static_cast<double>(f.trust());
    return r;
}

void foresight()
{
    const Followed deaf = follow(0), good = follow(1, 1e9f, 3), lie = follow(-1, 1e9f, 3);
    yes("targets that come true are trusted", good.trust > 0.9);
    yes("and the camera stays closer to the vehicle", good.worst < 0.5 * deaf.worst);
    yes("zero from a vehicle that sends no target is not believed", deaf.trust < 0.1);
    yes("nor is the opposite turn", lie.trust < 0.1);
    yes("which costs at most 12 degrees more than hearing nothing", lie.worst < deaf.worst + 12 * DEG);
    yes("even the first time", follow(-1).worst < deaf.worst + 20 * DEG);
    yes("messages that stop in a turn leave the measured turn", follow(1, 1.5f).worst < deaf.worst + 5 * DEG);
    Foresight f;
    const float nothing = f.step(1000000, {1000000, NAN, true}, 0, 0.002f);
    near("a target that is no number is nothing", nothing, 0, 0);
    Foresight hurt;
    hurt.step(1000000, {1000000, NAN, true}, 0, 0.002f);
    for (int n = 1; n < 1000; n++) {
        const uint64_t now = 1000000U + static_cast<uint64_t>(n) * 2000U;
        hurt.step(now, {now, 1.0f, true}, 1.0f, 0.002f);
    }
    yes("and does no harm to the next ones", hurt.trust() > 0.8f && hurt.rads() > 0.9f);
    float most = 0;
    for (int n = 1; n < 2000; n++) {
        const uint64_t now = 1000000U + static_cast<uint64_t>(n) * 2000U;
        most = fmaxf(most, f.step(now, {now, 99.0f, true}, 0, 0.002f));
    }
    yes("an absurd target stays below 150 deg/s", most <= 2.618f);
}

// Worst horizon error in degrees while the vehicle rolls and its messages come this late.
double late_vehicle(uint8_t improvements, double late_s, double stop_s = 1e9, bool wrong = false)
{
    Loop l = flying(improvements, [](double t) {
        Sim::Base_Motion m;
        const double a = std::min(1.0, std::max(0.0, t - 2));
        m.angle_rad = {a * 8 * DEG * std::sin(4 * t), a * 6 * DEG * std::sin(3 * t), a * 20 * DEG * std::sin(2 * t)};
        return m;
    });
    std::vector<Attitude> sent;
    size_t next = 0;
    l.tamper = [&](Loop &x) {
        if (x.tick % 80 == 0) {
            sent.push_back(x.plant.vehicle(x.input.time_us + static_cast<uint64_t>(late_s * 1e6)));
            if (wrong) sent.back().quaternion_wxyz[1] += 0.05f;
        }
        while (next < sent.size() && sent[next].time_us <= x.input.time_us) {
            if (x.time_s() < stop_s || x.time_s() > stop_s + 1) x.input.aircraft = sent[next];
            next++;
        }
    };
    double worst = 0;
    l.run(14, [&] {
        if (l.time_s() > 7) worst = std::max({worst, std::fabs(l.roll_deg()), std::fabs(l.pitch_deg())});
    });
    return l.output.faults ? 99 : worst;
}

void vehicle_sync()
{
    const double old = late_vehicle(0, 0.12), synced = late_vehicle(SYNC_VEHICLE, 0.12);
    yes("a late vehicle attitude tilts stock's horizon", old > 1.0);
    yes("not when it is compared with its own time", synced < 0.35 * old);
    yes("nor when it comes at once", late_vehicle(SYNC_VEHICLE, 0.0) < 0.5);
    yes("nor after a second without messages", late_vehicle(SYNC_VEHICLE, 0.12, 9) < 0.35 * old);
    yes("a vehicle whose horizon is off harms no more than before", late_vehicle(SYNC_VEHICLE, 0.12, 1e9, true) < late_vehicle(0, 0.12, 1e9, true) + 0.5);
}

// A stiff axis with a resonant arm, as the bench would measure it.
std::vector<Tune::Point> measured(double k, double arm_hz, double damping, double delay_s)
{
    std::vector<Tune::Point> points;
    for (const double hz : Tune::sweep()) {
        const Tune::Complex s(0, 2 * M_PI * hz);
        const double w = 2 * M_PI * arm_hz;
        points.push_back({hz, k / (s + 2.0) * std::exp(-s * delay_s) * w * w / (s * s + 2 * damping * w * s + w * w)});
    }
    return points;
}

void measured_loops()
{
    const auto easy = measured(40, 500, 0.1, 0.0005), hard = measured(140, 250, 0.04, 0.0008);
    const Axis_Loop kept = Tune::choose(easy, STOCK_LOOP[ROLL]), chosen = Tune::choose(hard, STOCK_LOOP[ROLL]);
    yes("stock's loop stays where it has margin", std::memcmp(&kept, &STOCK_LOOP[ROLL], sizeof(kept)) == 0);
    yes("stock's loop has none on this arm", Tune::least_margin(hard, STOCK_LOOP[ROLL]) < 0.1);
    yes("the chosen loop has", Tune::least_margin(hard, chosen) >= 0.25);
    Stabiliser s;
    Stabiliser_Config c = Sim::Gimbal_Plant::controller_config(4000);
    c.improvements = TUNED_LOOPS;
    c.loop[YAW] = chosen;
    yes("a chosen loop is accepted", s.init(c));
    for (float Axis_Loop::*member : {&Axis_Loop::kp, &Axis_Loop::ki, &Axis_Loop::kd, &Axis_Loop::angle, &Axis_Loop::gyro_hz, &Axis_Loop::notch_hz}) {
        for (const float bad : {-1.0f, NAN, 2000.0f}) {
            c.loop[YAW] = chosen;
            c.loop[YAW].*member = bad;
            no("a loop with a bad value is refused", s.init(c));
        }
    }
    Notch n;
    n.configure(4000, 250);
    double through = 0, blocked = 0;
    for (int i = 0; i < 8000; i++) {
        const double slow = std::sin(2 * M_PI * 20 * i / 4000.0);
        const double out = static_cast<double>(n.apply(static_cast<float>(slow)));
        if (i > 4000) through = std::max(through, std::fabs(out));
    }
    n.reset();
    for (int i = 0; i < 8000; i++) {
        const double out = static_cast<double>(n.apply(static_cast<float>(std::sin(2 * M_PI * 250 * i / 4000.0))));
        if (i > 4000) blocked = std::max(blocked, std::fabs(out));
    }
    yes("the notch passes slow motion and blocks the arm", through > 0.98 && blocked < 0.2);
}

void switched_off()
{
    const auto base = [](double t) {
        Sim::Base_Motion m;
        m.angle_rad = {0.1 * std::sin(3 * t), 0.05 * std::sin(5 * t), 0.2 * std::sin(t)};
        return m;
    };
    Loop plain = flying(0, base), filled = flying(0, base);
    Stabiliser_Config c = Sim::Gimbal_Plant::controller_config(4000);
    c.loop[PITCH].kp = 9;
    filled.stabiliser.init(c);
    filled.tamper = [](Loop &l) { l.input.yaw_intent = {l.input.time_us, 2.0f, true}; };
    bool same = true;
    plain.run(5, [&] {
        filled.step();
        if (plain.time_s() > 2.5 && plain.time_s() < 2.5003) {
            plain.stabiliser.command_angle(-0.5f, 0.3f);
            filled.stabiliser.command_angle(-0.5f, 0.3f);
        }
        for (int i = 0; i < 3; i++) same &= plain.output.q_v[i] == filled.output.q_v[i];
    });
    yes("with every improvement off, each voltage is the same to the last bit", same);
}

void bounds()
{
    Loop l = flying(ALL_IMPROVEMENTS, [](double t) {
        Sim::Base_Motion m;
        m.angle_rad = {0.3 * std::sin(20 * t), 0.3 * std::sin(17 * t), 0.5 * std::sin(9 * t)};
        return m;
    });
    bool within_limit = true, finite_drive = true;
    l.tamper = [](Loop &x) {
        for (float &v : x.input.probe_v) v = x.tick % 3 ? 50.0f : NAN;
        x.input.yaw_intent = {x.input.time_us, x.tick % 2 ? NAN : -INFINITY, true};
        x.input.voltage_limit_v[PITCH] = x.time_s() > 3 ? 1.0f : 5.0f;
        x.input.voltage_limit_v[YAW] = x.time_s() > 3 ? 0.0f : 5.0f;
    };
    l.run(6, [&] {
        for (int i = 0; i < 3; i++) {
            within_limit &= fabsf(l.output.q_v[i]) <= l.input.voltage_limit_v[i];
            finite_drive &= std::isfinite(l.output.q_v[i]);
        }
    });
    yes("no improvement passes the voltage limit", within_limit);
    yes("nor turns bad input into a bad voltage", finite_drive);

    Loop probed = flying(ALL_IMPROVEMENTS);
    probed.run(3);
    probed.input.probe_v[PITCH] = 50;
    probed.step();
    yes("the bench's probe is small", fabsf(probed.output.q_v[PITCH]) < Stabiliser::PROBE_MAX_V + 1);

    // A reversed motor is for the controller to stop. Until then it must not run away faster than with stock.
    Sim::Plant_Config reversed;
    reversed.motor_sign[YAW] = -1;
    double speed[2];
    for (int n = 0; n < 2; n++) {
        Loop r = flying(n ? ALL_IMPROVEMENTS : 0, nullptr, reversed);
        r.run(0.5);
        speed[n] = std::fabs(r.plant.joint_rads()[YAW]);
    }
    yes("a reversed motor runs away no faster", speed[1] <= 1.01 * speed[0]);
}

void still()
{
    // Empty data everywhere: no messages, no commands, stock's loops. No limit cycle.
    Loop l = flying(ALL_IMPROVEMENTS);
    l.input.yaw_mode = Yaw_Mode::LOCK;
    double swing = 0, drive = 0;
    l.run(3);
    l.run(20, [&] {
        swing = std::max({swing, std::fabs(l.roll_deg()), std::fabs(l.pitch_deg())});
        for (const float q : l.output.q_v) drive = std::max(drive, std::fabs(static_cast<double>(q)));
    });
    yes("twenty seconds at rest are quiet", swing < 0.4 && drive < 1.0 && l.output.state == Stabiliser_State::STABILISE);
}

const Case CASES[] = {
    {"BETTER-SMOOTH", "smooth_target", smooth_target}, {"BETTER-SMOOTH", "goal_stream", goal_stream},
    {"BETTER-AHEAD", "foresight", foresight},          {"BETTER-SYNC", "vehicle_sync", vehicle_sync},
    {"BETTER-LOOPS", "measured_loops", measured_loops}, {"BETTER-OFF", "switched_off", switched_off},
    {"BETTER-BOUNDS", "bounds", bounds},               {"BETTER-BOUNDS", "still", still},
};

}  // namespace

int main() { return run(CASES); }
