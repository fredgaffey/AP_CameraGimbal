// Chooses the loop gains of one axis from its measured response. Host code, no hardware access.
//
// The bench injects a small sine voltage while stock's gains hold the camera, and measures the camera's
// turn rate. Rate over total voltage is then the axis as it really is: torque, inertia, arm resonance and
// every delay together. Nothing is assumed about the motor. The search keeps the margins that stock's gains
// have on that same measurement, or better, and takes no loop that is worse than stock's in any of the
// four ways a camera is disturbed.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <vector>

#include "../core/stabiliser.h"

namespace Tune {

using Complex = std::complex<double>;

struct Point {
    double hz;
    Complex rads_per_v;  // unfiltered turn rate for one volt in the direction that turns it up
};

// Collects one sine at a time. Feed every tick.
class Sine {
public:
    Sine(double hz, double tick_hz) : hz_(hz), step_(2 * M_PI * hz / tick_hz) {}
    float volts(float amplitude) const { return static_cast<float>(amplitude * std::sin(phase_)); }
    void add(double volts, double rads, bool keep)
    {
        if (keep) {
            const Complex turn = std::polar(1.0, -phase_);
            volts_ += volts * turn;
            rads_ += rads * turn;
        }
        phase_ += step_;
    }
    Point point() const { return {hz_, rads_ / volts_}; }

private:
    double hz_, step_, phase_{0};
    Complex volts_{}, rads_{};
};

// The sines to use: dense where an arm resonance may hide.
inline std::vector<double> sweep()
{
    std::vector<double> hz;
    for (double f = 4; f < 1000; f *= f < 150 ? 1.13 : 1.035) hz.push_back(f);
    return hz;
}

inline Complex low_pass(Complex z, double cutoff_hz, double tick_hz)
{
    const Complex p = (z - 1.0) / (z + 1.0) / std::tan(M_PI * cutoff_hz / tick_hz);
    return 1.0 / (p * p + std::sqrt(2.0) * p + 1.0);
}

inline Complex notch(Complex z, double notch_hz, double tick_hz)
{
    if (notch_hz <= 0) return 1;
    const Complex p = (z - 1.0) / (z + 1.0) / std::tan(M_PI * notch_hz / tick_hz);
    return (p * p + 2 * static_cast<double>(Gimbal::Notch::DEPTH) * p + 1.0) / (p * p + 2 * static_cast<double>(Gimbal::Notch::WIDTH) * p + 1.0);
}

// Volts for one rad/s of turn: the loops of the stabiliser at 4 kHz with the angle loop at 500 Hz.
inline Complex controller(const Gimbal::Axis_Loop &loop, double hz, double tick_hz)
{
    const Complex s(0, 2 * M_PI * hz), z = std::exp(s / tick_hz);
    const Complex rate = static_cast<double>(loop.kp) + static_cast<double>(loop.ki) / (1.0 - 1.0 / z) + static_cast<double>(loop.kd) * (1.0 - 1.0 / z);
    const Complex angle = static_cast<double>(loop.angle) * (1.0 - std::exp(-s * 0.002)) / (s * 0.002) * std::exp(-s * 0.001) / s;
    return rate * (low_pass(z, loop.gyro_hz, tick_hz) + angle * low_pass(z, loop.gyro_hz, tick_hz)) * notch(z, loop.notch_hz, tick_hz);
}

struct Judgement {
    bool stable;
    double margin;  // least distance of the loop from -1
    double sway;    // camera angle from a push that is the same at every slow frequency
    double noise;   // volts from gyro noise
    double quiver;  // camera rate from gyro noise
    double kick;    // camera rate from a shaking torque, up to 300 Hz
};

inline Judgement judge(const std::vector<Point> &axis, const Gimbal::Axis_Loop &loop, double gain = 1, double delay_s = 0, double tick_hz = 4000)
{
    Judgement j{true, 1e9, 0, 0, 0, 0};
    double turned = 0, previous = 0;
    for (size_t n = 0; n < axis.size(); n++) {
        const Complex c = controller(loop, axis[n].hz, tick_hz), s(0, 2 * M_PI * axis[n].hz);
        const Complex plant = axis[n].rads_per_v * gain * std::exp(-s * delay_s), back = 1.0 + plant * c;
        const double phase = std::arg(back), width = (n ? std::log(axis[n].hz / axis[n - 1].hz) : 0) * axis[n].hz;
        if (n) turned += std::remainder(phase - previous, 2 * M_PI);
        previous = phase;
        j.margin = std::min(j.margin, std::abs(back));
        if (axis[n].hz < 60) j.sway += std::norm(plant / back / s / s) * width;
        j.noise += std::norm(c / back) * width;
        j.quiver += std::norm(plant * c / back) * width;
        if (axis[n].hz < 300) j.kick += std::norm(plant / back) * width;
    }
    // A stable loop of this kind turns once from its three low integrators to the far end.
    j.stable = turned > 0.5 * M_PI && turned < 2.5 * M_PI;
    j.sway = std::sqrt(j.sway);
    j.noise = std::sqrt(j.noise);
    j.quiver = std::sqrt(j.quiver);
    j.kick = std::sqrt(j.kick);
    return j;
}

// With the gain 30 % lower and 40 % higher, and with another 0.25 ms of delay.
inline double least_margin(const std::vector<Point> &axis, const Gimbal::Axis_Loop &loop)
{
    double least = 1e9;
    for (const auto &[gain, delay_s, part] : {std::array<double, 3>{1, 0, 1}, {0.7, 0, 0.7}, {1.4, 0, 0.7}, {1, 0.00025, 0.8}}) {
        const Judgement j = judge(axis, loop, gain, delay_s);
        least = std::min(least, j.stable ? j.margin / part : 0.0);
    }
    return least;
}

// Stock's loop where it has enough margin: in the benchmark no finer loop made the picture steadier.
// Otherwise the steadiest loop that is safe, or if none is, the one with the widest margin.
inline Gimbal::Axis_Loop choose(const std::vector<Point> &axis, const Gimbal::Axis_Loop &stock)
{
    constexpr double ENOUGH = 0.3, NEEDED = 0.35;
    const double stocks = least_margin(axis, stock);
    if (stocks >= ENOUGH) return stock;
    const Judgement before = judge(axis, stock);
    const double same = stocks > 0.1 ? 1.02 : 3;  // near instability stock's own figures are no measure
    // The resonance is where the axis answers most compared with a plain inertia.
    double peak = 0, arm_hz = 0;
    for (const Point &p : axis) {
        const double size = std::abs(p.rads_per_v) * p.hz;
        if (p.hz > 150 && p.hz < 700 && size > peak) peak = size, arm_hz = p.hz;
    }
    Gimbal::Axis_Loop best = stock, safest = stock;
    double least = 1e9, most = stocks;
    const auto consider = [&](const Gimbal::Axis_Loop &loop) {
        const Judgement j = judge(axis, loop);
        const double score = j.sway / before.sway + j.quiver / before.quiver + j.kick / before.kick + j.noise / before.noise;
        if (!j.stable || j.margin < most || j.sway > same * before.sway || j.quiver > same * before.quiver ||
            j.kick > same * before.kick || j.noise > same * before.noise || (most >= NEEDED && score >= least)) {
            return;
        }
        const double margin = least_margin(axis, loop);
        if (margin >= NEEDED && score < least) best = loop, least = score;
        if (margin > most) safest = loop, most = std::min(margin, NEEDED);
    };
    for (const double notch_hz : {0.0, arm_hz})
        for (const double gyro_hz : {200.0, 300.0})
            for (double kp = 0.5; kp < 16; kp *= 1.2)
                for (const double integral : {0.01, 0.02, 0.03, 0.05})
                    for (const double damping : {0.0, 0.5, 1.0, 2.0})
                        for (const double angle : {35.0, 55.0, 75.0})
                            consider({static_cast<float>(kp), static_cast<float>(kp * integral), static_cast<float>(kp * damping),
                                      static_cast<float>(angle), static_cast<float>(gyro_hz), static_cast<float>(notch_hz)});
    return least < 1e9 ? best : safest;
}

}  // namespace Tune
