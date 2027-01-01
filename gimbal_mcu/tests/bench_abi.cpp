// C interface for bench_stock.py: the original program flies the benchmark's gimbals.
#include "bench_control.h"

using namespace Bench;

extern "C" {

Run *bench_new(unsigned seed, const char *kind) { return new Run(flawed_plant(seed), Flight(kind, seed)); }
void bench_free(Run *run) { delete run; }
int bench_follow(const Run *run) { return run->flight.follow; }

// Returns false after the last tick. Accelerometer in g, gyro in degrees per second, in camera axes.
// command: 0 none, 1 angle, 2 speed, then pitch and yaw in degrees. message: 0 or 1, then a quaternion.
int bench_tick(Run *run, const float q_v[3], int stabilising, double acc[3], double gyro[3], double joint_deg[3],
               double command[3], double message[5])
{
    run->advance(q_v, stabilising);
    command[0] = message[0] = 0;
    for (const Command &c : run->due()) {
        command[0] = c.what == Command::ANGLE ? 1 : 2;
        command[1] = c.pitch_deg;
        command[2] = c.yaw_deg;
    }
    Message m;
    Gimbal::Attitude attitude;
    if (run->receive(m, attitude)) {
        message[0] = 1;
        for (int i = 0; i < 4; i++) message[i + 1] = attitude.quaternion_wxyz[i];
    }
    const Gimbal::Imu_Raw raw = run->plant.imu();
    acc[0] = raw.accel[0] / 4096.0, acc[1] = -raw.accel[2] / 4096.0, acc[2] = raw.accel[1] / 4096.0;
    gyro[0] = raw.gyro[0] / 65.536, gyro[1] = -raw.gyro[2] / 65.536, gyro[2] = raw.gyro[1] / 65.536;
    const Gimbal::Encoder_Raw encoder = run->plant.encoder();
    for (int i = 0; i < 3; i++) {
        const int moved = (encoder.count[i] - Sim::Gimbal_Plant::NEUTRAL[i] + 6144) % 4096 - 2048;
        joint_deg[i] = (i == 0 ? -1 : 1) * moved * 360.0 / 4096;
    }
    return !run->done();
}

void bench_result(const Run *run, char *text, int size) { std::snprintf(text, static_cast<size_t>(size), "%s", run->result().c_str()); }

}  // extern "C"
