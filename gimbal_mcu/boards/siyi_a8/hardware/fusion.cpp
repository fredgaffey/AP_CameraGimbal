// The real attitude estimator with a gyro whose bias moves with temperature, the camera held level.
// Arguments: bias at start deg/s, tempco deg/s/K, rise K, time constant s, noise deg/s, accel drift mg, seconds.
// Prints: worst tilt error in deg after the first 10 s, worst error of the roll and pitch bias in deg/s,
// heading drift at the end in deg/min, worst filter status.
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include <algorithm>
#include <random>

#include "core/estimator.h"
#include "core/units.h"

int main(int argc, char **argv)
{
    if (argc != 8) return 2;
    double a[7];
    for (int i = 0; i < 7; i++) a[i] = atof(argv[i + 1]);
    Gimbal::Attitude_Estimator estimator;
    estimator.reset();
    std::mt19937 random(1);
    std::normal_distribution<double> normal(0.0, 1.0);
    double tilt = 0, residual = 0, heading_then = 0, heading_now = 0;
    int worst = 0;
    const int ticks = int(a[6] * 1000);
    for (int i = 0; i < ticks; i++) {
        const double t = i * 1e-3, warm = 1 - exp(-t / a[3]);
        const double bias = a[0] + a[1] * a[2] * warm, tip = a[5] * 1e-3 * warm;
        const double rad = M_PI / 180;
        const Gimbal::Vector3 gyro{float((bias + a[4] * normal(random)) * rad), float((bias + a[4] * normal(random)) * rad),
                                   float((bias + a[4] * normal(random)) * rad)};
        const Gimbal::Vector3 accel{float(tip + 0.002 * normal(random)), float(0.002 * normal(random)), float(1 + 0.002 * normal(random))};
        estimator.update(accel, gyro, i ? 1e-3f : 0.0f, nullptr);
        const auto now = estimator.attitude();
        if (i == ticks - 60000) heading_then = now.yaw_rad;
        heading_now = now.yaw_rad;
        if (t < 10) continue;
        tilt = std::max({tilt, fabs(now.roll_rad / rad), fabs(now.pitch_rad / rad)});
        const auto b = estimator.bias_rads();
        residual = std::max({residual, fabs(fabs(b.x / rad) - fabs(bias)), fabs(fabs(b.y / rad) - fabs(bias))});
        worst = std::max(worst, int(estimator.status()));
    }
    printf("%.4f %.4f %.3f %d\n", tilt, residual, remainder(heading_now - heading_then, 2 * M_PI) * 180 / M_PI, worst);
}
