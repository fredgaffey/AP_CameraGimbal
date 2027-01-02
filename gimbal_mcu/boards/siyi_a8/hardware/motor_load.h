// How long the A8 mini's motors may work hard. core/motor_load.h has the rule.
//
// Stock: function 0x0802EE30 of 0.4.9, once per ms, run in an emulator. It reaches neutral after 113971 ms and
// off after 173971 ms, from rest at 2 V or more.
// Bench: half of stock's times, and the step above 3 V. Source: the heat model in this folder on branch
// gimbal-mcu-thermal (README.md, "Answers"). At 5 V, 87 s passes a limit in 20 % of its samples and 10 s in
// 0.3 %. The motor resistance behind that is a guess until it is measured.
// Stock's fast rule, above 4.5 V for 0.25 s, is in core/stabiliser.cpp and holds in both.
#pragma once

#include "../../../core/profile.h"

namespace Siyi_A8 {

constexpr Gimbal::Motor_Load_Rules MOTOR_LOAD = {
    2.0f, 1.9f,  // clip and leak, V
    3.0f, 2.0f,  // strong and reduced, V. Stock also answers overload with 2 V
    // threshold, most, V ms; neutral and off, us above the threshold; time above strong, us
    {2700.0f, 3000.0f, 30000500, 60000500, 10000000},  // bench:   57 s, 87 s, 10 s
    {5400.0f, 6000.0f, 60001000, 120001000, 0},        // flight: 114 s, 174 s, no such step in stock
};

}  // namespace Siyi_A8
