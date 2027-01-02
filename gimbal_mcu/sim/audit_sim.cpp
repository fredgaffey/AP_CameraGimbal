// Host-only. Run with nice -n 10 gimbal_mcu/sim/audit_sim [case].
// 0 = fault reproduced (or control checks passed), 1 = absent, 2 = invalid setup.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../tests/random_plant.h"
#include "../tests/stabiliser_rig.h"

namespace {
using namespace Sim;
using Gimbal::PITCH;
using Gimbal::ROLL;
using Gimbal::YAW;
constexpr float off[3]{};
constexpr double gravity = 9.80665;

void require(bool ok, const char *what)
{
    if (!ok) {
        std::fprintf(stderr, "Invalid setup or control: %s\n", what);
        std::exit(2);
    }
}

Plant_Config balanced()
{
    Plant_Config c;
    c.camera_moment_kgm = c.gyro_bias_degs = {};
    c.gyro_noise_degs = c.accel_noise_g = 0;
    return c;
}

Plant_Config free_body()
{
    auto c = balanced();
    c.viscous_nms = c.coulomb_nm = c.back_emf_nms = {};
    return c;
}

// Settle with no drive, sampling every tick as in stabiliser_rig.h.
// Check the pose, rates and a live IMU before applying any stimulus.
Gimbal_Plant rest(const Plant_Config &c, Vec q = {})
{
    Gimbal_Plant p(c);
    p.set_joint(q);
    Gimbal::Imu_Raw sample{};
    for (int k = 0; k < 48; ++k) {
        p.step(off, {});
        sample = p.imu();
    }
    require(p.joint_rad() == q && p.joint_rads() == Vec{}, "stationary joints");
    require(sample.accel[1] > 1500 && sample.gyro[0] == 0, "live quiet IMU");
    return p;
}

bool stop()
{
    auto c = free_body();
    const Vec q{0.4, c.stop_rad[PITCH][1], 0};
    auto p = rest(c, q);
    // Contact alone balances this torque. There is no free-axis impulse.
    p.disturb({0, 0.003, 0});
    for (unsigned k = 0; k < c.tick_hz / 10; ++k) {
        p.step(off, {});
        require(p.joint_rad()[PITCH] == q[PITCH], "pitch remains against stop");
    }
    std::printf("stop: yaw after 100 ms %.6g rad, %.6g rad/s (expect zero)\n",
                p.joint_rad()[YAW], p.joint_rads()[YAW]);
    return std::abs(p.joint_rads()[YAW]) > 0.01;
}

bool stiction()
{
    auto c = balanced();
    const Vec q{0.4, 0, 0};
    auto p = rest(c, q);
    // Each joint can separately balance its applied torque at zero speed.
    p.disturb({0, 0.75 * c.coulomb_nm[PITCH], 0.75 * c.coulomb_nm[YAW]});
    for (unsigned k = 0; k < c.tick_hz; ++k) p.step(off, {});
    std::printf("stiction: pitch %.9g rad, yaw %.9g rad after 1 s (expect zero)\n",
                p.joint_rad()[PITCH], p.joint_rad()[YAW]);
    return std::max(std::abs(p.joint_rad()[PITCH]), std::abs(p.joint_rad()[YAW])) > 1e-8;
}

bool winding()
{
    auto c = free_body();
    c.back_emf_nms = Plant_Config{}.back_emf_nms;
    // J w' = T + F, tau T' = kV - b w - T. Constant inputs, zero initial current.
    const double J = c.camera_inertia[0], tau = c.winding_s, b = c.back_emf_nms[PITCH];
    const double t = 1.0 / c.tick_hz, k = c.torque_nm_per_v[PITCH];
    const double d = std::sqrt(1 - 4 * tau * b / J);
    const double slow = (-1 + d) / (2 * tau), fast = (-1 - d) / (2 * tau);
    const auto exact = [&](double volts, double force) {
        const double final = (k * volts + force) / b;
        const double a = (force / J + fast * final) / (slow - fast);
        return a * std::expm1(slow * t) - (a + final) * std::expm1(fast * t);
    };
    const double expected = exact(1, 0), pushed = exact(0, k);
    std::printf("winding: expected 1 V %.9g, external push %.9g rad/s\n", expected, pushed);
    bool voltage_error = false, emf_error = false;
    for (unsigned n : {1u, 4u, 128u}) {
        c.substeps = n;
        auto p = rest(c), push = rest(c);
        const float v[]{0, -1, 0};
        p.step(v, {});
        require(p.joint_rads() == Vec{}, "one tick demand delay");
        p.step(v, {});
        push.disturb({0, k, 0});
        push.step(off, {});
        const double w = p.joint_rads()[PITCH], u = push.joint_rads()[PITCH];
        require(w > 0 && u > 0, "pitch sign");
        std::printf("  %u substeps: %.9g (%+.2f%%), push %.9g\n", n, w, 100 * (w / expected - 1), u);
        if (n == 4) voltage_error = std::abs(w / expected - 1) > 0.1;
        if (n == 128) emf_error = std::abs(u - pushed) > 1e-5;
    }
    return voltage_error || emf_error;
}

bool inertia()
{
    // Same seed interval as run_stabiliser.py:208. Exercise the real rig first.
    Test::Loop loop(Test::random_plant(0));
    loop.run(2);
    require(loop.output.state == Gimbal::Stabiliser_State::STABILISE && !loop.output.faults,
            "seed 0 stabilised");
    auto impossible = [](Vec i) {
        // Ixx + Iyy - Izz = 2 integral z^2 dm >= 0, and cyclic permutations.
        return 2 * *std::max_element(i.begin(), i.end()) > i[0] + i[1] + i[2] + 1e-14;
    };
    int cameras = 0, frames = 0;
    for (unsigned seed = 0; seed < 120; ++seed) {
        const auto c = Test::random_plant(seed);
        cameras += impossible(c.camera_inertia);
        frames += impossible(c.roll_frame_inertia) || impossible(c.yaw_frame_inertia);
    }
    std::printf("inertia: %d/120 impossible cameras, %d/120 impossible frame sets\n", cameras, frames);
    return cameras || frames;
}

bool delay()
{
    bool aliased = false;
    for (unsigned ticks : {1u, 15u, 16u}) {
        auto c = balanced();
        c.imu_delay_ticks = ticks;
        auto p = rest(c);
        Base_Motion base{};
        base.accel_mss[0] = gravity / 4;
        unsigned first = 99;
        for (unsigned i = 0; i <= ticks + 1; ++i) {
            p.step(off, base);
            const auto raw = p.imu();
            require(raw.accel[1] == 4096, "IMU remains level");
            if (raw.accel[0] == 1024) first = std::min(first, i);
        }
        std::printf("delay: requested %u ticks, measured %u\n", ticks, first);
        if (ticks < 16) require(first == ticks, "short delay");
        else aliased = first == 0;
    }
    return aliased;
}


// Independent scalar kinetic energy. Resolve yaw about vertical into the
// rolled frame, then resolve the transverse components along camera Y and Z.
double energy(const Plant_Config &c, Vec q, Vec v)
{
    const double x = -v[YAW] * std::sin(q[ROLL]), z = v[YAW] * std::cos(q[ROLL]);
    const double cp = std::cos(q[PITCH]), sp = std::sin(q[PITCH]);
    const auto sq = [](double a) { return a * a; };
    const auto &a = c.camera_inertia, &b = c.roll_frame_inertia;
    return 0.5 * (c.yaw_frame_inertia[2] * sq(v[YAW]) +
                  b[0] * sq(x) + b[1] * sq(v[ROLL]) + b[2] * sq(z) +
                  a[0] * sq(x + v[PITCH]) + a[1] * sq(cp * v[ROLL] + sp * z) +
                  a[2] * sq(cp * z - sp * v[ROLL]));
}

double coast(unsigned n)
{
    auto c = free_body();
    c.substeps = n;
    c.camera_inertia = {1.4e-5, 1.7e-5, 2e-5};
    c.roll_frame_inertia = {1.2e-5, 9e-6, 8e-6};
    auto p = rest(c, {0.28, -0.51, 0.2});
    p.disturb({0.001, -0.001, 0.002});
    for (int k = 0; k < 80; ++k) p.step(off, {});
    p.disturb({});
    const Vec q = p.joint_rad(), v = p.joint_rads();
    const double start = energy(c, q, v);
    require(start > 1e-5, "mixed-axis launch");
    p.step(off, {});
    // Euler-Lagrange in free flight: d/dt(dT/dv_i) = dT/dq_i.
    for (int i = 0; i < 3; ++i) {
        constexpr double h = 1e-4;
        auto partial = [&](Vec a, Vec b, bool momentum) {
            double &u = momentum ? b[i] : a[i];
            u += h;
            const double high = energy(c, a, b);
            u -= 2 * h;
            return (high - energy(c, a, b)) / (2 * h);
        };
        const double dp = partial(p.joint_rad(), p.joint_rads(), true) - partial(q, v, true);
        require(std::abs(dp * c.tick_hz - partial(q, v, false)) < 2e-8, "free coupled torques");
    }
    for (int k = 1; k < 800; ++k) p.step(off, {});
    const double drift = std::abs(energy(c, p.joint_rad(), p.joint_rads()) / start - 1);
    std::printf("coast: %u substeps, 200 ms relative energy drift %.5g\n", n, drift);
    return drift;
}

void controls()
{
    const double coarse = coast(1), fine = coast(4);
    require(fine < 1e-4 && fine <= coarse + 1e-10, "energy convergence");
    auto c = free_body();
    c.substeps = 1;
    auto p = rest(c);
    p.config().camera_moment_kgm = Plant_Config{}.camera_moment_kgm;
    const Vec m = p.config().camera_moment_kgm;
    p.step(off, {});
    const auto v = p.joint_rads();
    require(std::abs(v[PITCH] * c.tick_hz * c.camera_inertia[0] + gravity * m[1]) < 1e-12 &&
            std::abs(v[ROLL] * c.tick_hz * (c.camera_inertia[1] + c.roll_frame_inertia[1]) -
                     gravity * m[0]) < 1e-12 && v[YAW] == 0, "gravity torque");

    c = balanced();
    c.imu_delay_ticks = 0;
    auto s = rest(c);
    Base_Motion base{};
    base.angle_rad = {0.25, -0.3, 0.5};
    base.accel_mss = {1, -2, 0.5};
    s.set_base(base);
    // Gentle yaw ramp below breakaway. Rotate world vectors into the sensor
    // with inverse planar rotations, first undoing yaw, then roll and pitch.
    for (int k = 1; k <= 800; ++k) {
        const double t = double(k) / c.tick_hz;
        base.angle_rad[YAW] = 0.5 + 2 * t * t;
        s.step(off, base);
        const auto raw = s.imu();
        require(s.joint_rads() == Vec{}, "held joints on moving base");
        const auto check = [&](Vec w, const int16_t *words, double scale) {
            const auto undo = [&](int i, int j, double a) {
                const double u = w[i], b = w[j];
                w[i] = u * std::cos(a) + b * std::sin(a);
                w[j] = b * std::cos(a) - u * std::sin(a);
            };
            undo(0, 1, base.angle_rad[YAW]);
            undo(2, 0, base.angle_rad[ROLL]);
            undo(1, 2, base.angle_rad[PITCH]);
            require(std::abs(words[0] - scale * w[0]) <= 1 &&
                    std::abs(words[1] - scale * w[2]) <= 1 &&
                    std::abs(words[2] + scale * w[1]) <= 1, "IMU projection");
        };
        check({1, -2, gravity + 0.5}, raw.accel, 4096 / gravity);
        check({0, 0, 4 * (t - 0.5 / c.tick_hz)}, raw.gyro, 65.536 / Test::DEG);
    }
    for (unsigned hz : {1000u, 4000u, 8000u}) {
        auto config = balanced();
        config.tick_hz = hz;
        config.substeps = 32000 / hz;
        auto noise = rest(config);
        noise.config().gyro_noise_degs = 0.08;
        noise.config().accel_noise_g = 0.003;
        double g2 = 0, a2 = 0;
        for (int k = 0; k < 10000; ++k) {
            noise.step(off, {});
            const auto raw = noise.imu();
            g2 += std::pow(raw.gyro[0] / 65.536, 2);
            a2 += std::pow(raw.accel[0] / 4096., 2);
        }
        std::printf("noise: %u Hz, per-sample RMS %.5g deg/s, %.5g g\n",
                    hz, std::sqrt(g2 / 10000), std::sqrt(a2 / 10000));
    }
}
} // namespace

int main(int argc, char **argv)
{
    if (argc > 2) return 2;
    if (argc == 1 || !std::strcmp(argv[1], "controls")) {
        controls();
        if (argc == 2) return 0;
    }
    const struct { const char *name; bool (*run)(); } cases[] = {
        {"stop", stop}, {"winding", winding}, {"inertia", inertia}, {"stiction", stiction}, {"delay", delay}};
    bool matched = false, all = true;
    for (const auto &test : cases) {
        if (argc == 2 && std::strcmp(argv[1], test.name)) continue;
        matched = true;
        const bool reproduced = test.run();
        std::printf("%s %s\n", test.name, reproduced ? "reproduced" : "absent");
        all &= reproduced;
    }
    return !matched ? 2 : all ? 0 : 1;
}
