// Flies each law over the same flawed gimbals and flights. One JSON line per flight.
// Usage: bench_control FIRST_SEED COUNT LAW...      laws: stock, now
#include "bench_control.h"

#include <cstring>

using namespace Bench;

namespace {

// Stock is the core with stock's own heading rules. bench_stock.py shows that it gives the
// numbers of the original program. "now" adds this project's protections, still with stock's gains.
Gimbal::Stabiliser_Config law_config(const std::string &law)
{
    Gimbal::Stabiliser_Config c = Sim::Gimbal_Plant::controller_config(HZ);
    c.stock_heading = law == "stock";
    return c;
}

std::string fly(const Gimbal::Stabiliser_Config &config, const Sim::Plant_Config &plant, const Flight &flight, uint32_t *faults = nullptr)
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
        input.time_us = static_cast<uint64_t>(std::llround(run.time_s() * 1e6));
        // Lock only once flying, as the stock program loads its mode.
        input.yaw_mode = flight.follow || run.time_s() < 1.2 ? Gimbal::Yaw_Mode::FOLLOW : Gimbal::Yaw_Mode::LOCK;
        Message message;
        run.receive(message, input.aircraft);
        input.imu = run.plant.imu();
        input.encoder = run.plant.encoder();
        stabiliser.step(input, output);
    }
    if (faults) *faults = output.faults;
    return run.result();
}

// The real gimbal flies on stock's gains, so a mechanism that they cannot hold still is not one of its kind.
bool stock_holds(const Sim::Plant_Config &plant)
{
    const std::string r = fly(law_config("stock"), plant, Flight("hover", 1));
    const auto value = [&r](const char *name) { return std::atof(r.c_str() + r.find(name) + std::strlen(name) + 2); };
    return value("outside_s") == 0 && value("hiss_v") < 0.1;
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc < 4) return 2;
    const uint32_t first = static_cast<uint32_t>(std::atoi(argv[1])), count = static_cast<uint32_t>(std::atoi(argv[2]));
    for (uint32_t seed = first; seed < first + count; seed++) {
        const Sim::Plant_Config plant = flawed_plant(seed);
        if (!stock_holds(plant)) {
            std::printf("{\"seed\": %u, \"refused\": true}\n", seed);
            continue;
        }
        for (int n = 3; n < argc; n++) {
            const Gimbal::Stabiliser_Config config = law_config(argv[n]);
            for (const char *kind : KINDS) {
                uint32_t faults = 0;
                const std::string r = fly(config, plant, Flight(kind, seed), &faults);
                std::printf("{\"seed\": %u, \"law\": \"%s\", \"faults\": %u, %s\n", seed, argv[n], faults, r.c_str());
            }
        }
    }
}
