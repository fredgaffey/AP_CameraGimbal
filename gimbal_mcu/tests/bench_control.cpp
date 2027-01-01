// Flies each law over the same flawed gimbals and flights. One JSON line per flight.
// Usage: bench_control FIRST_SEED COUNT LAW...      laws: stock, now, and
// own:MASK, where MASK adds Improvement values. Loops are tuned as on the real bench, by measuring each gimbal first.
// own:MASK:blind never hears the autopilot's yaw rate target, so it can only react.
// LAW@1000 runs the control at 1 kHz (or 2000, 4000, 8000), for weaker and stronger controllers.
#include "bench_control.h"

#include <cstring>

#include "../tools/tune_axis.h"

using namespace Bench;

namespace {

// Stock is the core with stock's own heading rules. bench_stock.py shows that it gives the
// numbers of the original program. "now" adds this project's protections, still with stock's gains.
// The gimbal stands still, held by stock's gains, while one axis at a time is shaken by sines.
void tune_on_bench(Gimbal::Stabiliser_Config &c, const Sim::Plant_Config &p)
{
    Test::Loop bench(p);
    bench.run(2.5);
    for (int axis = 0; axis < 3; axis++) {
        std::vector<Tune::Point> points;
        for (const double hz : Tune::sweep()) {
            Tune::Sine sine(hz, HZ);
            const int settle = static_cast<int>(0.05 * HZ), ticks = settle + static_cast<int>(std::ceil(std::max(3.0, 0.12 * hz)) / hz * HZ);
            for (int n = 0; n < ticks; n++) {
                // Three samples of the rate around the drive: what the drive is, the gyro shows one tick later.
                bench.input.probe_v[axis] = sine.volts(Gimbal::Stabiliser::PROBE_MAX_V);
                bench.step();
                const Gimbal::Imu_Raw &raw = bench.input.imu;
                const double rads = (axis == 0 ? -raw.gyro[2] : axis == 1 ? raw.gyro[0] : raw.gyro[1]) / 65.536 * DEG;
                sine.add((axis == 0 ? 1 : -1) * bench.output.q_v[axis], rads, n >= settle);
            }
            points.push_back(sine.point());
        }
        bench.input.probe_v[axis] = 0;
        c.loop[axis] = Tune::choose(points, Gimbal::STOCK_LOOP[axis]);
        if (std::getenv("BENCH_TRACE")) {
            const Tune::Judgement a = Tune::judge(points, Gimbal::STOCK_LOOP[axis]), b = Tune::judge(points, c.loop[axis]);
            const Gimbal::Axis_Loop &l = c.loop[axis];
            std::fprintf(stderr, "seed %u axis %d K %.0f arm %.0f | margin %.2f | kp %.2f ki %.3f kd %.1f angle %.0f gyro %.0f notch %.0f margin %.2f, against stock: sway %.2f quiver %.2f kick %.2f noise %.2f\n",
                         p.seed, axis, std::abs(points[10].rads_per_v) * 2 * M_PI * points[10].hz, p.arm_hz, Tune::least_margin(points, Gimbal::STOCK_LOOP[axis]),
                         l.kp, l.ki, l.kd, l.angle, l.gyro_hz, l.notch_hz, Tune::least_margin(points, l), b.sway / a.sway, b.quiver / a.quiver, b.kick / a.kick, b.noise / a.noise);
        }
    }
}

Gimbal::Stabiliser_Config law_config(const std::string &law, const Sim::Plant_Config &p)
{
    const size_t at = law.find('@');
    Gimbal::Stabiliser_Config c = Sim::Gimbal_Plant::controller_config(at == std::string::npos ? 4000 : static_cast<unsigned>(std::atoi(law.c_str() + at + 1)));
    c.stock_heading = law.rfind("stock", 0) == 0;
    if (law.rfind("own:", 0) == 0) {
        c.improvements = static_cast<uint8_t>(std::atoi(law.c_str() + 4));
        if (c.improvements & Gimbal::TUNED_LOOPS) tune_on_bench(c, p);
    }
    return c;
}

std::string fly(const Gimbal::Stabiliser_Config &config, bool blind, const Sim::Plant_Config &plant, const Flight &flight, uint32_t *faults = nullptr)
{
    Run run(plant, flight);
    Gimbal::Stabiliser stabiliser;
    if (!stabiliser.init(config)) return {};
    Gimbal::Stabiliser_Input input{};
    Gimbal::Stabiliser_Output output{};
    output.state = Gimbal::Stabiliser_State::OFF;
    input.enable = input.imu_valid = true;
    for (float &limit : input.voltage_limit_v) limit = 5.0f;
    while (!run.done()) {
        run.advance(output.q_v, output.state == Gimbal::Stabiliser_State::STABILISE);
        for (const Command &c : run.due()) {
            if (c.what == Command::ANGLE) {
                stabiliser.command_angle(static_cast<float>(c.pitch_deg * DEG), static_cast<float>(c.yaw_deg * DEG));
            } else {
                input.rate_rads[Gimbal::PITCH] = static_cast<float>(c.pitch_deg * DEG);
                input.rate_rads[Gimbal::YAW] = static_cast<float>(c.yaw_deg * DEG);
            }
        }
        input.imu = run.plant.imu();  // each tick, since the part samples on
        if (std::lround(run.time_s() * HZ) % (HZ / config.tick_hz)) continue;  // the drive holds its last value
        input.time_us = static_cast<uint64_t>(std::llround(run.time_s() * 1e6));
        // Lock only once flying, as the stock program loads its mode.
        input.yaw_mode = flight.follow || run.time_s() < 1.2 ? Gimbal::Yaw_Mode::FOLLOW : Gimbal::Yaw_Mode::LOCK;
        Message message{};
        if (run.receive(message, input.aircraft)) {
            input.yaw_intent = {input.time_us, static_cast<float>(message.target_rads), !blind};
        }
        input.encoder = run.plant.encoder();
        stabiliser.step(input, output);
    }
    if (faults) *faults = output.faults;
    return run.result();
}

// The real gimbal flies on stock's gains, so a mechanism that they cannot hold still is not one of its kind.
bool stock_holds(const Sim::Plant_Config &plant)
{
    const std::string r = fly(law_config("stock", plant), true, plant, Flight("hover", 1));
    const auto value = [&r](const char *name) { return std::atof(r.c_str() + r.find(name) + std::strlen(name) + 2); };
    return value("outside_s") == 0 && value("hiss_v") < 0.1;
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    for (int n = 3; n < argc; n++) {
        if (std::strstr(argv[n], "@8000")) HZ = 8000;
    }
    const uint32_t first = static_cast<uint32_t>(std::atoi(argv[1])), count = static_cast<uint32_t>(std::atoi(argv[2]));
    for (uint32_t seed = first; seed < first + count; seed++) {
        const Sim::Plant_Config plant = flawed_plant(seed);
        if (!stock_holds(plant)) {
            std::printf("{\"seed\": %u, \"refused\": true}\n", seed);
            continue;
        }
        for (int n = 3; n < argc; n++) {
            const Gimbal::Stabiliser_Config config = law_config(argv[n], plant);
            for (const char *kind : KINDS) {
                uint32_t faults = 0;
                const std::string r = fly(config, std::strstr(argv[n], ":blind"), plant, Flight(kind, seed), &faults);
                std::printf("{\"seed\": %u, \"law\": \"%s\", \"faults\": %u, %s\n", seed, argv[n], faults, r.c_str());
            }
        }
    }
}
