// The benchmark for camera motion: random flawed gimbals, random flights and fixed measures.
// It was fixed before the first line of the control law it judges. Change it only to correct a fault
// in the benchmark itself, and then measure every law again.
//
// SYNTHETIC. No motor value is measured. Only a result that holds over the whole range means anything.
// The sitl flights replay what ArduPilot's own simulator did and sent (record_sitl.py).
#pragma once

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "random_plant.h"
#include "stabiliser_rig.h"

namespace Bench {

using Sim::Vec;
using Test::DEG;
inline unsigned HZ = 4000;  // of the plant. Set before the first flight
constexpr double BEGIN_S = 3.0, END_S = 8.0;  // measured part of a flight
constexpr const char *KINDS[] = {"hover", "gust", "vibration", "turn", "follow", "fast_pan", "slow_pan", "step",
                                 "track", "knock", "start", "sitl_lock", "sitl_follow"};

struct Dice {
    std::mt19937 random;
    explicit Dice(uint32_t seed) : random(seed) {}
    double flat(double low, double high) { return std::uniform_real_distribution<double>(low, high)(random); }
    double log(double low, double high) { return low * std::pow(high / low, flat(0, 1)); }
    double sign() { return flat(-1, 1) < 0 ? -1 : 1; }
};

// A board's own ranges, one "name low high" per line, from GIMBAL_BENCH_RANGES (bench_ranges.py writes it
// from the board's hardware file). Without it the generic ranges below and in random_plant.h hold.
inline const std::map<std::string, std::array<double, 2>> &board_ranges()
{
    static const std::map<std::string, std::array<double, 2>> ranges = [] {
        std::map<std::string, std::array<double, 2>> all;
        if (const char *path = std::getenv("GIMBAL_BENCH_RANGES")) {
            std::ifstream file(path);
            std::string name;
            std::array<double, 2> r;
            while (file >> name >> r[0] >> r[1]) all[name] = r;
            if (all.empty() || !file.eof()) {
                std::fprintf(stderr, "%s is not a list of ranges\n", path);
                std::exit(2);
            }
        }
        return all;
    }();
    return ranges;
}

inline void use_board(Sim::Plant_Config &c, uint32_t seed)
{
    Dice d(seed * 15485863U + 3U);
    const auto draw = [&d](const std::string &name, double &value) {
        const auto found = board_ranges().find(name);
        if (found != board_ranges().end()) value = d.log(found->second[0], found->second[1]);
        return found != board_ranges().end();
    };
    const char *axes[3] = {"roll", "pitch", "yaw"};
    for (size_t i = 0; i < 3; i++) {
        const std::string axis = std::string("_") + axes[i];
        draw("torque_nm_per_v" + axis, c.torque_nm_per_v[i]);
        draw("back_emf_nms" + axis, c.back_emf_nms[i]);
        draw("coulomb_nm" + axis, c.coulomb_nm[i]);
        draw("viscous_nms" + axis, c.viscous_nms[i]);
        draw("camera_inertia" + axis, c.camera_inertia[i]);
        draw("roll_frame_inertia" + axis, c.roll_frame_inertia[i]);
        draw("yaw_frame_inertia" + axis, c.yaw_frame_inertia[i]);
        draw("encoder_error_rad", c.encoder_error_rad[i]);
        if (draw("gyro_bias_degs", c.gyro_bias_degs[i])) c.gyro_bias_degs[i] *= d.sign();
        if (draw("camera_moment_kgm" + axis, c.camera_moment_kgm[i])) c.camera_moment_kgm[i] *= d.sign();
    }
    draw("gyro_noise_degs", c.gyro_noise_degs);
    draw("accel_noise_g", c.accel_noise_g);
    draw("winding_s", c.winding_s);
}

// The declared mechanisms of random_plant.h with every flaw added.
inline Sim::Plant_Config flawed_plant(uint32_t seed)
{
    Sim::Plant_Config c = Test::random_plant(seed);
    Dice d(seed * 7919U + 17U);
    for (int i = 0; i < 3; i++) {
        c.stiction[i] = d.flat(1.0, 1.6);
        c.cogging_nm[i] = d.log(2e-5, 3e-4);
        c.ripple[i] = d.flat(0, 0.06);
        c.encoder_error_rad[i] = d.flat(0, 0.8) * DEG;
        c.gyro_bias_degs[i] = d.flat(-0.1, 0.1);
    }
    c.cogs_per_turn = d.flat(0, 1) < 0.5 ? 84 : 36;
    c.encoder_noise_counts = d.flat(0, 0.7);
    c.gyro_noise_degs = d.log(0.04, 0.16);
    c.accel_noise_g = d.log(0.002, 0.008);
    c.imu_delay_ticks = static_cast<unsigned>(d.flat(0, 3));
    c.arm_hz = d.log(180, 600);
    c.arm_damping = d.log(0.03, 0.12);
    c.supply = d.flat(0.8, 1.05);
    c.sag_per_v = d.flat(0, 0.02);
    use_board(c, seed);
    c.tick_hz = HZ;
    c.demand_delay_ticks *= HZ / 4000;
    c.imu_delay_ticks *= HZ / 4000;
    return c;
}

struct Recording {
    std::vector<Vec> angle;  // roll, pitch, yaw left positive, unwrapped, rad, every 20 ms
    std::vector<double> target_rads;  // yaw left positive
};

inline const std::vector<Recording> &recordings()
{
    static const std::vector<Recording> all = [] {
        const char *path = std::getenv("GIMBAL_SITL_FLIGHTS");
        std::ifstream file(path ? path : "gimbal_mcu/tests/data/sitl_flights.csv");
        std::map<std::string, Recording> flights;
        std::string line;
        std::getline(file, line);
        while (std::getline(file, line)) {
            const std::string name = line.substr(0, line.find(','));
            std::replace(line.begin(), line.end(), ',', ' ');
            std::istringstream text(line.substr(name.size()));
            double ms, roll, pitch, yaw, target;
            text >> ms >> roll >> pitch >> yaw >> target;
            Recording &r = flights[name];
            yaw *= -1e-5;
            if (!r.angle.empty()) yaw = r.angle.back()[2] + std::remainder(yaw - r.angle.back()[2], 2 * M_PI);
            r.angle.push_back({roll * 1e-5, pitch * 1e-5, yaw});
            r.target_rads.push_back(-target * 1e-4);
        }
        if (flights.size() != 4) {
            std::fprintf(stderr, "sitl_flights.csv is missing. Set GIMBAL_SITL_FLIGHTS\n");
            std::exit(2);
        }
        std::vector<Recording> list;
        for (auto &f : flights) list.push_back(std::move(f.second));
        return list;
    }();
    return all;
}

struct Command {
    enum { ANGLE, SPEED } what;
    double at_s, pitch_deg, yaw_deg;  // degrees, or degrees per second. Yaw is left positive
};

// AUTOPILOT_STATE_FOR_GIMBAL_DEVICE as it arrives.
struct Message {
    double sent_s, arrives_s;
    Vec angle;            // the aircraft's when it was sent
    double yaw_rads;      // about Z up
    double target_rads;   // where the autopilot wants that rate to be
};

struct Flight {
    std::string kind;
    bool follow{false}, linked{false};
    std::vector<Command> commands;
    std::deque<Message> messages;
    std::array<std::array<Vec, 4>, 3> swing{};  // amplitude rad, rad/s, phase, for roll, pitch, yaw
    std::array<std::array<Vec, 2>, 3> shake{};  // the same, from the propellers
    std::array<Vec, 3> push{};                  // acceleration m/s^2, rad/s, phase
    std::array<Vec, 3> rattle{};                // the same, from the propellers
    double turn_rad{}, turn_s{1};
    Vec knock_nm{};
    double mount_hz, mount_damping;
    double track_rads[2]{}, track_rad[2]{};
    Vec start_joint{};
    const Recording *recording{};
    double record_from_s{};

    Flight(const std::string &name, uint32_t seed) : kind(name)
    {
        const size_t index = static_cast<size_t>(std::find(std::begin(KINDS), std::end(KINDS), name) - std::begin(KINDS));
        Dice d(seed * 104729U + static_cast<uint32_t>(index) * 31U);
        const auto is = [this](const char *k) { return kind == k; };
        const bool sitl = is("sitl_lock") || is("sitl_follow");
        mount_hz = d.log(12, 40);
        mount_damping = d.flat(0.1, 0.3);
        // A multirotor in calm air always moves a little. Commands are judged near rest.
        const bool quiet = is("step") || is("track") || is("fast_pan") || is("slow_pan");
        const double size = is("gust") ? d.flat(5, 9) : is("start") ? 3.0 : quiet ? 0.3 : sitl ? 0.5 : d.flat(1, 3);
        for (size_t axis = 0; axis < 3; axis++) {
            for (Vec &s : swing[axis]) {
                const double hz = d.log(0.25, is("gust") ? 4.0 : 2.5);
                s = {size * DEG * d.flat(0.3, 1) / (1 + hz), 2 * M_PI * hz, d.flat(0, 2 * M_PI)};
            }
            const double buzz = is("vibration") ? d.log(0.01, 0.05) : 0.003, blade = 2 * M_PI * d.log(70, 220);
            shake[axis] = {{{buzz * DEG, blade, d.flat(0, 6)}, {buzz * DEG / 3, 2 * blade, d.flat(0, 6)}}};
            push[axis] = {is("gust") ? d.flat(0.5, 2) : 0.2, 2 * M_PI * d.log(0.3, 2), d.flat(0, 6)};
            rattle[axis] = {is("vibration") ? d.flat(5, 20) : 1.0, blade, d.flat(0, 6)};
        }
        if (is("turn") || is("follow")) {
            turn_rad = d.sign() * d.flat(50, 100) * DEG;
            turn_s = d.flat(1.5, 3);
        }
        follow = is("follow") || is("sitl_follow");
        if (sitl) {
            recording = &recordings()[seed % 4];
            // A part that the joints can follow: within 120 degrees of yaw and 20 of roll.
            const auto within_reach = [this] {
                for (double t = 2; t < END_S; t += 0.02) {
                    const Vec a = recording->angle[sample(t)];
                    if (std::fabs(a[2] - recording->angle[sample(2)][2]) > 120 * DEG || std::fabs(a[0]) > 20 * DEG) return false;
                }
                return true;
            };
            do record_from_s = d.flat(0, 0.02 * static_cast<double>(recording->angle.size()) - 7.5);
            while (!within_reach());
        }
        if (is("fast_pan")) {
            commands = {{Command::SPEED, BEGIN_S, -d.flat(20, 45), d.sign() * 75}, {Command::SPEED, BEGIN_S + 1.2, 0, 0}};
        } else if (is("slow_pan")) {
            commands = {{Command::SPEED, BEGIN_S, d.sign() * d.flat(1, 4), d.sign() * d.flat(1, 6)}};
        } else if (is("step")) {
            commands = {{Command::ANGLE, BEGIN_S, -d.flat(10, 50), d.sign() * d.flat(10, 60)}};
        } else if (is("track")) {
            for (size_t i = 0; i < 2; i++) {
                track_rads[i] = 2 * M_PI * d.flat(0.15, 0.5);
                track_rad[i] = d.flat(4, 12) * DEG;
            }
            const double gap = 1 / d.log(10, 50), late = d.flat(0.02, 0.08);
            double last = 0;
            for (double t = BEGIN_S; t < END_S; t += gap) {
                last = std::max(last + 0.001, t + late + d.flat(0, 0.5) * gap);
                commands.push_back({Command::ANGLE, last, wanted(t)[1] / DEG, wanted(t)[2] / DEG});
            }
        } else if (is("knock")) {
            for (double &torque : knock_nm) torque = d.sign() * d.log(2e-3, 8e-3);
        } else if (is("start")) {
            start_joint = {d.flat(-15, 15) * DEG, d.flat(-40, 20) * DEG, d.flat(-90, 90) * DEG};
        }
        linked = sitl || seed % 2 == 0;
        if (linked) {
            // 5 to 50 Hz, 20 to 200 ms late, with jitter and, in a third of the flights, gaps of 0.6 s.
            // One target in seven does not match what the aircraft does.
            const double gap = 1 / (d.flat(0, 1) < 0.5 ? 50.0 : d.log(5, 50)), late = d.log(0.02, 0.2), jitter = d.flat(0, 0.03);
            const double lost_at = d.flat(0, 1) < 0.33 ? d.flat(3, 6) : 1e9, lie = d.flat(0, 1) < 1.0 / 7 ? d.flat(-1.5, 1) : 1;
            double last = 0;
            for (double t = d.flat(0, gap); t < END_S; t += gap) {
                last = std::max(last + 0.0005, t + late + d.flat(0, jitter));
                if (t > lost_at && t < lost_at + 0.6) continue;
                messages.push_back({t, last, aircraft(t), (aircraft(t + 0.005)[2] - aircraft(t - 0.005)[2]) / 0.01, lie * target_rads(t)});
            }
        }
    }

    static double ease(double x)
    {
        x = std::clamp(x, 0.0, 1.0);
        return x - std::sin(2 * M_PI * x) / (2 * M_PI);
    }

    // Where a perfect camera points: roll, pitch, yaw, added to its pose at the beginning.
    Vec wanted(double t) const
    {
        Vec pose{};
        if (kind == "track") {
            for (size_t i = 0; i < 2; i++) pose[i + 1] = t < BEGIN_S ? 0 : track_rad[i] * std::sin(track_rads[i] * (t - BEGIN_S));
            return pose;
        }
        for (size_t n = 0; n < commands.size(); n++) {
            const Command &c = commands[n];
            const double end = n + 1 < commands.size() ? commands[n + 1].at_s : 1e9;
            const double time = c.what == Command::SPEED ? std::clamp(t, c.at_s, end) - c.at_s : t >= c.at_s;
            pose[1] += c.pitch_deg * DEG * time;
            pose[2] += c.yaw_deg * DEG * time;
        }
        return pose;
    }

    double turned(double t) const { return turn_rad * ease((t - BEGIN_S - 0.3) / turn_s); }

    // The autopilot's target: in the recording as it was sent, otherwise 0.15 s ahead of the turn.
    double target_rads(double t) const
    {
        if (recording) return recording->target_rads[sample(t)];
        return (turned(t + 0.155) - turned(t + 0.145)) / 0.01;
    }
    size_t sample(double t) const
    {
        const double at = (record_from_s + std::max(0.0, t - 2.0)) / 0.02;
        return std::min(static_cast<size_t>(at), recording->angle.size() - 3);
    }

    Vec aircraft(double t) const
    {
        const double ramp = kind == "start" ? 1 : ease((t - 2.0) / 0.8);
        Vec a{};
        for (size_t axis = 0; axis < 3; axis++)
            for (const Vec &s : swing[axis]) a[axis] += ramp * s[0] * std::sin(s[1] * t + s[2]);
        a[2] += turned(t);
        if (recording) {
            const size_t n = sample(t), before = n ? n - 1 : 0;
            const double x = (record_from_s + std::max(0.0, t - 2.0)) / 0.02 - static_cast<double>(n);
            for (size_t axis = 0; axis < 3; axis++) {  // Catmull-Rom
                const double p0 = recording->angle[before][axis], p1 = recording->angle[n][axis],
                             p2 = recording->angle[n + 1][axis], p3 = recording->angle[n + 2][axis];
                a[axis] += p1 + 0.5 * x * (p2 - p0 + x * (2 * p0 - 5 * p1 + 4 * p2 - p3 + x * (3 * (p1 - p2) + p3 - p0)));
            }
            a[2] -= recording->angle[sample(0)][2];
        }
        return a;
    }
    void propellers(double t, Sim::Base_Motion &m) const
    {
        const double ramp = kind == "start" ? 1 : ease((t - 2.0) / 0.8);  // it starts on the ground
        for (size_t axis = 0; axis < 3; axis++) {
            for (const Vec &s : shake[axis]) m.angle_rad[axis] += ramp * s[0] * std::sin(s[1] * t + s[2]);
            m.accel_mss[axis] = ramp * (push[axis][0] * std::sin(push[axis][1] * t + push[axis][2]) +
                                        rattle[axis][0] * std::sin(rattle[axis][1] * t + rattle[axis][2]));
        }
    }
};

// One gimbal on one flight. The law under test only supplies voltages.
class Run {
public:
    Run(const Sim::Plant_Config &config, const Flight &what) : plant(config), flight(what), sky_(Sim::Plant_Config{})
    {
        mount_ = flight.aircraft(0);
        plant.set_base(pose(0));
        plant.set_joint(flight.start_joint);
    }

    double time_s() const { return static_cast<double>(tick_) / HZ; }
    bool done() const { return time_s() >= END_S; }

    // Move for one tick under these voltages and judge the camera.
    void advance(const float q_v[3], bool stabilising)
    {
        const double t = time_s();
        if (flight.kind == "knock") {
            const bool hit = (t > 4 && t < 4.02) || (t > 6 && t < 6.02);
            plant.disturb(hit ? flight.knock_nm : Vec{});
        }
        plant.step(q_v, pose(t));
        tick_++;
        measure(q_v, stabilising);
    }

    std::vector<Command> due()
    {
        std::vector<Command> now;
        while (next_ < flight.commands.size() && flight.commands[next_].at_s <= time_s()) now.push_back(flight.commands[next_++]);
        if (joint_yaw_deg_ > 1e8 && time_s() >= BEGIN_S) joint_yaw_deg_ = plant.joint_rad()[2] / DEG;
        for (Command &c : now) c.yaw_deg += c.what == Command::ANGLE ? joint_yaw_deg_ : 0;  // it is a joint angle
        return now;
    }
    // The newest message of this tick. Its attitude is filled in as the protocols deliver it.
    bool receive(Message &message, Gimbal::Attitude &attitude)
    {
        bool any = false;
        while (!flight.messages.empty() && flight.messages.front().arrives_s <= time_s()) {
            message = flight.messages.front();
            flight.messages.pop_front();
            any = true;
        }
        if (any) {
            sky_.set_base({message.angle, {}});
            attitude = sky_.vehicle(static_cast<uint64_t>(std::llround(time_s() * 1e6)));
        }
        return any;
    }

    std::string result() const;

    Sim::Gimbal_Plant plant;
    Flight flight;

private:
    // The mount is soft, so the gimbal's base follows the aircraft through a resonance.
    Sim::Base_Motion pose(double t)
    {
        const double w = 2 * M_PI * flight.mount_hz, dt = 1.0 / HZ;
        const Vec to = flight.aircraft(t);
        Sim::Base_Motion m;
        for (size_t i = 0; i < 3; i++) {
            mount_speed_[i] += (w * w * (to[i] - mount_[i]) - 2 * flight.mount_damping * w * mount_speed_[i]) * dt;
            mount_[i] += mount_speed_[i] * dt;
            m.angle_rad[i] = mount_[i];
        }
        flight.propellers(t, m);
        return m;
    }
    void measure(const float q_v[3], bool stabilising);

    Sim::Gimbal_Plant sky_;  // only turns the aircraft's angles into a message
    double joint_yaw_deg_{1e9};
    unsigned tick_{0}, origin_ticks_{}, ticks_{};
    size_t next_{0};
    Vec mount_{}, mount_speed_{}, origin_{}, last_{}, slow_{}, smooth_{};
    std::array<float, 3> last_q_{};
    double volts2_{}, hiss2_{}, peak_v_{}, ready_s_{-1}, outside_s_{}, trail2_{}, sustained2_{};
    Vec load2_{};
    std::vector<Vec> error_, rate_, camera_;  // degrees, degrees per second, at 1 kHz
};

inline double length(const Vec &v) { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

inline void Run::measure(const float q_v[3], bool stabilising)
{
    const double t = time_s();
    const Gimbal::Euler seen = plant.camera();
    const Vec angle{seen.roll_rad, seen.pitch_rad, seen.yaw_rad};
    if (stabilising && ready_s_ < 0) ready_s_ = t;
    if (t > BEGIN_S - 0.1 && t <= BEGIN_S) {
        for (size_t i = 0; i < 3; i++) origin_[i] += std::remainder(angle[i], 2 * M_PI);
        origin_ticks_++;
    }
    const Vec ideal = flight.wanted(t);
    Vec error;
    for (size_t i = 0; i < 3; i++) {
        error[i] = std::remainder(angle[i] - ideal[i] - origin_[i] / std::max(1U, origin_ticks_), 2 * M_PI) / DEG;
        const double rate = std::remainder(error[i] - last_[i], 360) * HZ;
        last_[i] = error[i];
        if (std::fabs(rate) < 2000) {  // not the step of the ideal itself
            const double FAST = 2 * M_PI * 200 / HZ;
            smooth_[i] += FAST / (1 + FAST) * (rate - smooth_[i]);
            slow_[i] += 2 * M_PI * 1 / HZ * (smooth_[i] - slow_[i]);
        }
    }
    if (t <= BEGIN_S) {
        std::copy(q_v, q_v + 3, last_q_.begin());
        return;
    }
    ticks_++;
    outside_s_ += stabilising ? 0 : 1.0 / HZ;
    trail2_ += std::pow(plant.joint_rad()[2] / DEG, 2);
    for (size_t i = 0; i < 3; i++) {
        volts2_ += q_v[i] * q_v[i];
        load2_[i] += (q_v[i] * q_v[i] - load2_[i]) / HZ;  // what warms one winding over a second
        sustained2_ = std::max(sustained2_, load2_[i]);
        hiss2_ += (q_v[i] - last_q_[i]) * (q_v[i] - last_q_[i]);
        peak_v_ = std::max(peak_v_, std::fabs(static_cast<double>(q_v[i])));
        last_q_[i] = q_v[i];
    }
    if (tick_ % (HZ / 1000) == 0) {
        error_.push_back(error);
        rate_.push_back({smooth_[0] - slow_[0], smooth_[1] - slow_[1], smooth_[2] - slow_[2]});
        const double yaw = camera_.empty() ? angle[2] / DEG : camera_.back()[2] + std::remainder(angle[2] / DEG - camera_.back()[2], 360);
        camera_.push_back({angle[0] / DEG, angle[1] / DEG, yaw});
    }
}

inline std::string Run::result() const
{
    const size_t count = error_.size();
    double sum = 0, peak = 0, blur = 0, jerk = 0;
    size_t blurred = 0;
    const bool pan = flight.kind == "fast_pan" || flight.kind == "slow_pan";
    for (size_t n = 0; n < count; n++) {
        Vec e = error_[n];
        if (flight.follow) e[2] = 0;  // the heading follows the aircraft by design
        sum += length(e) * length(e);
        peak = std::max(peak, length(e));
        const double t = BEGIN_S + 0.001 * static_cast<double>(n);
        const bool steady = flight.kind == "fast_pan" ? t > 3.7 && t < 4.2 : flight.kind == "step" ? t > 6.5 : t > (pan ? 4.0 : BEGIN_S);
        if (steady) {
            blur += length(rate_[n]) * length(rate_[n]);
            blurred++;
        }
    }
    // Peak jerk of the camera below 10 Hz, which the eye sees as a twitch. Three equal low passes.
    for (size_t i = 0; i < 3; i++) {
        double a = camera_[0][i], b = a, c = a, speed = 0, accel = 0;
        for (size_t n = 1; n < count; n++) {
            constexpr double K = 2 * M_PI * 10 * 0.001;
            const double was = c, was_speed = speed, was_accel = accel;
            a += K * (camera_[n][i] - a);
            b += K * (a - b);
            c += K * (b - c);
            speed = (c - was) * 1000;
            accel = (speed - was_speed) * 1000;
            if (n > 200) jerk = std::max(jerk, std::fabs(accel - was_accel) * 1000);
        }
    }
    double overshoot = 0, settle = 0, lag = 0;
    const double stop = flight.kind == "fast_pan" ? flight.commands[1].at_s : BEGIN_S;
    if (flight.kind == "fast_pan" || flight.kind == "step") {
        for (size_t i = 1; i < 3; i++) {
            const double way = flight.wanted(END_S)[i] > 0 ? 1 : -1;
            double rest = 0;  // an encoder that is off moves where a turn ends, not how
            for (size_t n = count - 500; n < count; n++) rest += error_[n][i] / 500;
            for (size_t n = static_cast<size_t>((stop - BEGIN_S) * 1000); n < count; n++) {
                overshoot = std::max(overshoot, way * (error_[n][i] - rest));
                if (std::fabs(error_[n][i] - rest) > 0.5) settle = std::max(settle, 0.001 * static_cast<double>(n) - (stop - BEGIN_S));
            }
        }
    }
    if (flight.kind == "track") {
        double best = 1e18;
        for (int shift = 0; shift < 500; shift += 2) {
            double cost = 0;
            for (size_t n = 1000; n < count; n += 5) {
                const double t = BEGIN_S + 0.001 * static_cast<double>(n);
                const Vec then = flight.wanted(t - 0.001 * shift), now = flight.wanted(t);
                for (size_t i = 1; i < 3; i++) cost += std::pow(error_[n][i] + (now[i] - then[i]) / DEG, 2);
            }
            if (cost < best) {
                best = cost;
                lag = 0.001 * shift;
            }
        }
    }
    char text[640];
    std::snprintf(text, sizeof text,
                  "\"kind\": \"%s\", \"rms_deg\": %.5f, \"peak_deg\": %.5f, \"blur_degs\": %.4f, \"overshoot_deg\": %.4f, "
                  "\"settle_s\": %.3f, \"lag_s\": %.3f, \"ready_s\": %.3f, \"volts_rms\": %.4f, \"heat_v2\": %.5f, "
                  "\"hiss_v\": %.5f, \"peak_v\": %.3f, \"outside_s\": %.4f, \"jerk_degsss\": %.0f, \"trail_deg\": %.3f, \"sustained_v\": %.4f}",
                  flight.kind.c_str(), std::sqrt(sum / static_cast<double>(count)), peak, std::sqrt(blur / static_cast<double>(blurred)),
                  overshoot, settle, lag, ready_s_ < 0 ? END_S : ready_s_, std::sqrt(volts2_ / ticks_), volts2_ / ticks_,
                  std::sqrt(hiss2_ / ticks_), peak_v_, outside_s_, jerk, std::sqrt(trail2_ / ticks_), std::sqrt(sustained2_));
    return text;
}

}  // namespace Bench
