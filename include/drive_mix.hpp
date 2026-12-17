#pragma once
// Driver control mixing. Left stick Y is forward and back, right stick X is turn.
// No PROS includes so tests/drive_mix_check.cpp can run it on a PC.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace drive_mix {

// Tuning knobs
inline constexpr double kDeadband = 0.04;     // fraction of stick ignored around centre (about 5 of 127)
inline constexpr double kThrottleExpo = 0.35; // 0 = linear, 1 = cubic. Higher gives finer slow driving. Was 0.2 (17 Dec: smoother)
// Nearly linear: equal stick travel gives equal extra turn, so the turn builds evenly
// instead of staying soft and then kicking in near full stick (0.4 felt weak and uneven).
inline constexpr double kTurnExpo = 0.3;      // higher gives finer small corrections, full stick is unchanged. Was 0.1 (17 Dec: smoother)
inline constexpr double kTurnScale = 1.0;     // overall turn authority. Lower = wider arcs, slower point turns
// Who gives way when forward + turn ask for more than a side can do.
// 0 = both shrink together (full speed full turn stops the inner wheel, turns slowly)
// 1 = turn wins (full speed full turn spins in place, forward drops to 0)
// 1 = turn wins: the turn is exactly as strong while driving as standing still, and
// forward only gives up what the turn needs. Full forward + full turn spins in place.
inline constexpr double kTurnPriority = 1.0;
// Tuned on paper for 2.75 in wheels at 450 rpm, 10.63 in track (about 65 in/s, 700 deg/s
// full spin). Each side is omni, traction, omni with the traction wheel in the middle, so
// the robot pivots on the traction wheels, the end omnis roll sideways, and point turns
// scrub very little. Real turn rates sit close to these numbers.
// Standing still: 10% stick about 39 deg/s, half stick about 314, 3/4 about 491, full 700.
// Driving forward turns at those same rates: full forward + half turn is about 36 in/s
// at 312 deg/s, + 3/4 turn about 19 in/s at 494 deg/s, + full turn spins in place.

// Stick to -1..1. The deadband edge ramps from 0 instead of stepping, then expo
// softens the middle while keeping full stick at full output.
inline double shape(int raw, double expo) {
    const double x = std::clamp(raw / 127.0, -1.0, 1.0);
    const double mag = std::fabs(x);
    if (mag <= kDeadband) return 0.0;
    const double y = std::copysign((mag - kDeadband) / (1.0 - kDeadband), x);
    return (1.0 - expo) * y + expo * y * y * y;
}

// Arcade mix. When forward + turn would pass full power, forward first gives up
// kTurnPriority of the overflow, then both sides scale by the same factor so the
// arc is kept. Everything is continuous, so turn and forward both respond at once
// at any speed. Returns tank powers in -127..127.
inline std::pair<int, int> mix(int rawThrottle, int rawTurn) {
    const double s = shape(rawTurn, kTurnExpo) * kTurnScale;
    double t = shape(rawThrottle, kThrottleExpo);
    const double over = std::max(0.0, std::fabs(t) + std::fabs(s) - 1.0);
    t = std::copysign(std::max(0.0, std::fabs(t) - kTurnPriority * over), t);
    const double l = t + s;
    const double r = t - s;
    const double peak = std::max({1.0, std::fabs(l), std::fabs(r)});
    return {static_cast<int>(std::lround(127.0 * l / peak)),
            static_cast<int>(std::lround(127.0 * r / peak))};
}

// Smoothing (17 Dec, Austin at the competition: "a little more smooth"). Each side's power may only change this
// much per 10 ms loop, so a slammed stick ramps instead of jumping. Speeding up 0 to full takes about 0.13 s,
// slowing down about 0.06 s (stopping stays quick). 127 = no smoothing.
inline constexpr int kSlewUp = 10, kSlewDown = 20;
inline int slew(int prev, int target) {
    const bool slowing = std::abs(target) < std::abs(prev) && (target == 0 || (target > 0) == (prev > 0));
    const int step = slowing ? kSlewDown : kSlewUp;
    return prev + std::clamp(target - prev, -step, step);
}

// Lift soft stops for driver control
// cmd -127..127 (+ = up), angleDeg from the bottom stop, topDeg the top of the
// stroke. Full power all the way to an end (6 Dec, Austin: by hand is always 127, the
// ramp near the ends is gone) and 0 at or past it. Power away from an end is never cut.
// An unknown angle or top skips that limit.
inline int liftPower(int cmd, double angleDeg, double topDeg) {
    if (cmd == 0 || !std::isfinite(angleDeg)) return cmd;
    const double room = cmd > 0 ? topDeg - angleDeg : angleDeg;
    return std::isfinite(room) && room <= 0.0 ? 0 : cmd;
}

}  // namespace drive_mix
