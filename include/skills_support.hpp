// skills_support.hpp - robot-side functions called by the ATTICUS skills routine
// (src/skills_dr4b.cpp). 14683A DR4B, V5RC Override, skills only.
//
// Status. Syntax-checked against the arc/GenClient headers in this repo, NOT run
// on a robot. Physical values (ports, mount positions, lift angles, bumper
// offsets) start as 0 / NAN so the build or the call refuses to run on a guess.
// Policy values (gates, ranges, speeds) have starting defaults marked (start),
// change them from the [reset] / [track] lines printed to the terminal.
//
// Frame (same as skills_dr4b.cpp) is the REAL 140.41 in field, inches, origin at
// field centre, +Y toward the red wall, heading 0 = facing the red wall, clockwise.
#pragma once
#include "main.h"
#include "gen/chassis/chassis.hpp"
#include "gen/chassis/odom.hpp"   // arc::getSpeed for the stop reset stillness check
#include "gen/electronics.h"
#include "lift_ctrl.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

extern arc::Chassis chassis;
extern arc::MotorGroup leftDrive, rightDrive;  // declared in main.cpp

// ============================================================== match clock
namespace skills {
// Clock checks at the Tall Goal. If a leg cannot finish inside 60 s the routine
// stops there, already touching the Midfield. Legs measured in ATTICUS v5 (no
// settling or lift waits), so each limit keeps about 1.4 s of margin. Tune from runs.
// Route v21, simulated: A takes 4.8 to 5.4 s from the Tall Goal release to its own release, B 4.7 s.
inline uint32_t kSkipALegAfterMs = 54200;   // A, (96,96)
inline uint32_t kLastLegStartMs = 54800;    // B, (120,120)
// The two red Midfield Pins, 5 points each. Three ways on from the first Tall Goal Pin (gen_route.py):
// both red Pins if that Pin is released by kMidWStartMs, else S (72,48) alone if the robot is at the back off
// point by kMidSStartMs, else neither. Each limit leaves room for A and B (10 points each) behind it.
// Simulated: the Pin is released at 43.6 s on average, both red Pins then take 5.5 s more than none, S alone 2.9 s.
// Raise the limits only after timing real runs.
inline uint32_t kMidWStartMs = 44500, kMidSStartMs = 47500;
// Checked at the Alliance Goal before each late piece. Past the limit the robot parks
// in the Midfield instead (+8). Start values are 60 s minus the simulated time for the
// piece and the park after it (sim-tuned drive gains). Retime from the [t] lines.
inline uint32_t kD24StartMs = 44000;          // back square + D24 unit onto the Alliance Goal, 12.1 s, then the park
inline uint32_t kLoaderCycleStartMs = 49500;  // one more bottom Loader load onto the Alliance Goal, 6.0 s (7.5 worst), then the park, 3.9 s
inline uint32_t kTallPinStartMs = 52300;      // bottom Loader Pin onto the Tall Goal, ends in the Midfield
inline uint32_t& startMs() { static uint32_t s = 0; return s; }
inline void markStart() { startMs() = pros::millis(); }
inline uint32_t elapsedMs() { return pros::millis() - startMs(); }
}  // namespace skills


// Devices are defined in main.cpp (ports live there).
extern arc::MotorGroup liftMotors, clawRollers, toggleMotors;
extern pros::Rotation liftRotation;
extern pros::Distance clawSensor, frontDist, leftDist, rightDist;

// ====================================================================== DR4B
namespace dr4b {
// Lift angle (deg) = stage 1 rotation from the rest pose (lift down on its stop
// at power-on). Read from the lift motor encoders through the 12T to 60T crank
// (kUseMotorEncoders) or from a rotation sensor on a stage 1 pivot.
// NAN means not tuned, and dr4b::to() ignores NAN targets.
inline bool kUseMotorEncoders = true;
// 12T to 60T (7 Dec, was 12T to 48T, 4): 5 lift motor degrees per degree of CRANK angle. The lift angle follows the crank
// through the two strings, see crankTurnForLift() below.
inline double kMotorDegPerLiftDeg = 5.0;
// LIFT LIMITS, in lift MOTOR degrees, zeroed with the lift resting on its stop. The driver
// soft stops and every auton target stay inside them. Stage 1 is 65 deg above level at 394 motor deg,
// so the top limit is a little under that (the same 95.4 deg of lift as with the single string).
inline double kBottomMotorDeg = 0.0, kTopMotorDeg = 460.0;   // 12 Dec, as built (see the two string notes below). Was 387 for Case B
// The 17 Nov height table (motor deg -> height: 0 3.2, 80 11.5, 160 20.2, 240 28.3, 320 34.9, 400 39.3,
// 412 39.7 in) is no longer used. It was for the lift before the hard stop and the link. Goal
// levels now come from the linkage and the link geometry below, or from a measured kLiftTable.
inline double kLoader = 0.0;      // pickup at the rest pose, object standing on the tiles (ASSUMED)
inline double kFloor = 0.0;       // same pickup pose for floor Cup+Pins (ASSUMED)
// The BACK OF THE LIFT decides these two (see rearIn() below). Folded, the rear end of the upper
// stage 1 bar is 10.27 in behind the robot origin, 1.72 in past the frame. It swings further back as
// the lift starts up (10.88 at 6 deg, 11.72 at 18, 12.0 at 33) and is over the wall top from 35 deg.
// So next to a wall the lift is either LOW or above 35 deg, never in between.
inline double kCarry = 4.0;       // STARTING VALUE. travel height with a held object, its bottom 2.2 in off the tiles. The lift's back
                                  // corners are then 11.7 in from the origin, and the Loader lane turns are 12.4 in from the wall
inline double kPreRaise = 4.0;    // STARTING VALUE. Was 18, a head start for tall stacks on the way out of the Loader. At 18 deg the
                                  // lift's back corners now reach 12.5 in and scrape the wall on the Loader lane turn. Keep it at kCarry
inline double kToggleUp = 40.0;   // STARTING VALUE (Pin bottom 15.7 in up, 1 in over the turning Toggle). Was 38.4 with the 13.5 in arm. claw and held Pin clear above the wall and Toggle while the paddle spins
                                  // (Toggle top 14.3 in up, 14.4 as it turns, paddle sweeps to 14.9 on the right)
// Goal placements used by the skills route, in route order. Filled by
// computeRouteTargets() from the stacking model below, do not type them in.
inline double kShort[6] = {NAN, NAN, NAN, NAN, NAN, NAN};     // Short Goal, placement 1..
inline double kAlliance[6] = {NAN, NAN, NAN, NAN, NAN, NAN};  // Alliance Goal, placement 1..
inline double kTall[5] = {NAN, NAN, NAN, NAN, NAN};                     // Tall Goal, placement 1..
inline double kAlliance2[2] = {NAN, NAN};                     // second red Alliance Goal (48,24), placement 1..
// Controller (volts per deg, volts per deg/s, gravity volts at the heaviest lift
// angle, see gravityShare)
// STARTING VALUES from the simulator, not tuned on the robot. 3 Dec: the lift now has 100 rpm (red)
// cartridges and a string, and these same values scored the same simulated with 0 to 2 bands.
// The notes below were written for 200 rpm cartridges WITH rubber band assist. Useful ranges: kP 1.2 to 2.5 (above 3 it overshoots),
// kD 0.07 to 0.15, kG 2.5 to 4.1 (heavier claw or weaker bands = more).
// Set kG by hand first: with kP, kD and kI at 0, raise it until the lift holds a Cup+Pin at 37 deg.
// WITHOUT bands the two 200 rpm motors are at their limit: about 7.6 N m at the 48T against a
// 6.3 to 7.9 N m load at 37 deg, so the lift stalls part way up and a hold needs 5 to 6.4 V.
// Bands should carry a third to a half of the lift's weight (2 to 4 N m at the 48T axle).
// 16 Dec, on the robot (red cartridges, two strings, no bands, empty claw): sent to 45 deg it stopped at
// 43.1 to 43.6 in every run and stayed there. At that error kP, the full integral (2 V) and kG add up to
// about 8 V, so the hold needs more than the trim was allowed to give. kG 3.3 -> 4.0, kIMaxV 2 -> 5.
// NOT tested yet. If the lift now overshoots or hunts at the top, bring kIMaxV back toward 3.
inline double kP = 1.8, kD = 0.1, kG = 4.0;
inline double kTolDeg = 0.75;  // STARTING VALUE (about 4 motor deg). The lift counts as there inside this.
                               // Keep kTolDeg x 0.42 in per deg under kDropClearIn, or releases land low
// Integral, volts per deg second. 0 = off. Tune kP, kD and kG first, then add a little if the
// lift stops a degree or two off target. It only acts inside kIZoneDeg and is capped at kIMaxV.
inline double kI = 4.0, kIZoneDeg = 3.0, kIMaxV = 5.0;
// Most volts the controller may use to let the lift DOWN. With the string the motors only unwind
// and the lift's own weight brings it down. Too many volts unwinds faster than the lift falls.
inline double kMaxDownV = 12.0;   // no limit while testing (upstream 5.0 for the string)
inline int kSettleMs = 60;   // waitSettled wants the lift inside kTolDeg for this long, not just passing through

inline arc::MotorGroup& motors() { return liftMotors; }

// ---- Link drive (Austin's numbers, 19 and 23 Nov) ----
// TWO STRINGS (12 Dec, one string from 3 Dec, a rigid link before that). The 60T gear turns a crank BAR that
// sticks out both ways from its axle. The UP string runs from the bar's front end to the tail of the lower
// stage 1 bar, in front of the bar's tower pivot. The DOWN string runs from the bar's back end to the same
// stage 1 bar behind the pivot, so the motors pull the lift DOWN as well as up.
// The crank turns the OTHER way from the single string (front end down = lift up).
// Crank bar: axle in one row of holes, string holes in the next row, 2.0 in along and 0.5 across.
// Stage 1 bar, as set here (Austin's drawing, Case B): tower pivot in the staggered MIDDLE row, string holes
// 1.75 in along and 0.25 across. UP string 6.15 in, DOWN string 6.44 in. The lift then turns further than
// the crank: 98 deg of lift for 78.8 of crank, and the DOWN string hangs up to 0.08 in loose mid stroke.
// Case A, pivot in an OUTER row (string holes 2.0 along and 0.5 across, like the crank bar), is a
// parallelogram: kTieIn 2.062, kTieOffDeg 14.04, kLinkIn 6.50, kTopMotorDeg 477, both strings 6.50 in
// and always snug, lift turn = crank turn.
// The lift rests on a hard stop with stage 1 at kStage1FoldedDeg.
// AS BUILT, 12 Dec (Austin's drawing): the stage 1 bar's string screws are in the MIDDLE row like its pivot, 4 holes
// (2.0 in) each side of it. Crank bars: UP screw 4 holes forward of the hole above the axle, DOWN screw 4 holes back
// from the hole below it. With the lift down the line through both crank screws is parallel to the lift bar, so it is
// close to a parallelogram: lift turn is about the crank turn, top at about 460 motor deg. UP string 6.47 in, DOWN 6.53 in
// by geometry, NOT measured. kTieIn was 1.768, kTieOffDeg 8.13, kLinkIn 6.155 for Case B above.
inline double kCrankFwdIn = 0.0, kCrankDownIn = 6.50;      // crank axle from the stage 1 tower pivot. MEASURE
inline double kCrankArmIn = 2.062;                         // axle to a string hole on the crank bar
inline double kTieIn = 2.000;                              // bar's tower pivot to the UP string hole
inline double kTieOffDeg = 0.0;                            // that hole's direction, above the bar's own line through the pivot
inline double kLinkIn = 6.470;                             // UP string, hole to hole. MEASURE the tied one
inline double kStage1FoldedDeg = -33.0;                    // stage 1 above level, resting on its stop
// Crank arm angle (deg from straight forward, + up) with stage 1 at aDeg above level.
inline double crankForStage(double aDeg) {
    const double a = (aDeg - kTieOffDeg) * M_PI / 180.0;
    const double dx = kTieIn * std::cos(a) - kCrankFwdIn, dy = -kTieIn * std::sin(a) + kCrankDownIn;
    const double d = std::hypot(dx, dy);
    const double c = std::clamp((kCrankArmIn * kCrankArmIn + d * d - kLinkIn * kLinkIn) / (2.0 * kCrankArmIn * d), -1.0, 1.0);
    return (std::atan2(dy, dx) - std::acos(c)) * 180.0 / M_PI;   // the bar's front end, under the axle to tie line
}
// Crank turn from the stop (deg) for a lift angle (stage 1 turn from the stop, deg), and back.
inline double crankTurnForLift(double liftDeg) {
    return crankForStage(kStage1FoldedDeg) - crankForStage(kStage1FoldedDeg + liftDeg);   // front end goes down as the lift goes up
}
inline double liftForCrankTurn(double crankDeg) {
    double lo = 0.0, hi = 115.0;   // crankTurnForLift rises all the way through this range
    if (crankDeg <= 0.0) return crankDeg;   // below the stop only while taring, same slope as just above it
    for (int i = 0; i < 40; ++i) {
        const double m = 0.5 * (lo + hi);
        (crankTurnForLift(m) < crankDeg ? lo : hi) = m;
    }
    return 0.5 * (lo + hi);
}
inline pros::Rotation& sensor() { return liftRotation; }
// NAN when nothing can be read. An unplugged motor reports infinity and is left out, so the
// other motor's encoder still gives the angle (both are on one shaft).
inline double angle() {
    if (kUseMotorEncoders) return liftForCrankTurn(lift_ctrl::meanFinite(motors().get_position_all()) / kMotorDegPerLiftDeg);
    const std::int32_t c = sensor().get_position();
    return c == PROS_ERR ? NAN : c / 100.0;   // centidegrees -> deg
}
inline std::atomic<double>& target() { static std::atomic<double> t{NAN}; return t; }

// Call in initialize() with the lift resting down on its stop.
inline void zeroAtRest() {
    motors().set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    motors().tare_position_all();
    if (!kUseMotorEncoders) sensor().reset_position();
}

inline double gravityShare(double a);   // defined with the stacking model below

inline void start() {
    static bool started = false;
    if (started) return;
    started = true;
    pros::Task([] {
        double prev = angle(), lastT = NAN;
        lift_ctrl::Integral integral;
        bool lost = false;
        while (true) {
            const double a = angle(), t = target();
            if (!std::isnan(t) && !std::isnan(kP) && !std::isnan(kD) && !std::isnan(kG)) {
                if (!std::isfinite(a)) {
                    // no lift angle at all: stop driving. Chasing a target blind would run it into a stop at 12 V
                    if (!lost) std::printf("[dr4b] NO ANGLE, lift motors or sensor unplugged. Lift stopped\n");
                    lost = true;
                    integral.sum = 0.0;
                    motors().brake();
                } else {
                    lost = false;
                    if (t != lastT) integral.sum = 0.0;   // new target, start the trim again
                    lastT = t;
                    const double vel = std::isfinite(prev) ? (a - prev) / 0.010 : 0.0;
                    const double v = std::clamp(kP * (t - a) - kD * vel + integral.step(t - a, 0.010, kI, kIZoneDeg, kIMaxV) +
                                                    kG * gravityShare(a), -kMaxDownV, 12.0);
                    motors().move_voltage(static_cast<int>(v * 1000.0));
                }
            }
            prev = a;
            pros::delay(10);
        }
    }, "dr4b");
}
inline void to(double deg) {
    if (std::isnan(deg)) { std::printf("[dr4b] target not tuned, ignored\n"); return; }
    start();
    target() = std::clamp(deg, liftForCrankTurn(kBottomMotorDeg / kMotorDegPerLiftDeg), liftForCrankTurn(kTopMotorDeg / kMotorDegPerLiftDeg));   // never past the limits
}
inline bool waitSettled(int timeoutMs) {
    if (std::isnan(target()) || std::isnan(kTolDeg)) return false;
    const auto end = pros::millis() + timeoutMs;
    lift_ctrl::Dwell dwell;
    while (pros::millis() < end) {
        if (dwell.step(std::fabs(target() - angle()) < kTolDeg, 10, kSettleMs)) return true;
        pros::delay(10);
    }
    std::printf("[dr4b] NOT settled after %d ms, target %.1f deg, at %.1f\n", timeoutMs, target().load(), angle());
    return false;
}

// ------------------------------------------------------------ stacking model
// Every Goal level is computed, nothing per level is typed in by hand.
//  0. Lift geometry. With kLiftTable empty the rise comes from the dr4b.step
//     linkage below. Once built, a measured table (angle, Pin bottom height)
//     with 8 to 10 points replaces it.
//  1. kLiftTable. Height of the BOTTOM of a held bare Pin above the tiles (in,
//     tape) at several lift angles (deg) across the stroke, sorted by angle.
//  2. kSeatIn. Height of the bottom of one object sitting in the EMPTY Goal.
//  3. kPitchIn. How much each nested object raises a stack. Stand 1 object and
//     a 5 object stack (Pin, Cup, Pin, Cup, Pin) on the tiles, pitch = (top of
//     5 - top of 1) / 4. Object CAD gives 3.32, an older reading 3.55, so measure.
//  4. kUnitBelowPinIn. How much lower the bottom of a held Cup+Pin sits than the
//     bottom of a held bare Pin, claw at the same angle.
// The claw drives in level, so the held object must pass OVER whatever is already
// on the Goal and then drop to nest. Release height = top of the stack on the Goal
// (or the Goal base when empty) + claw underside + drop clearance.
enum Goal { kShortGoal = 0, kAllianceGoal = 1, kTallGoal = 2 };
enum Held { kPin = 0, kCupPin = 1 };
// {lift angle deg, rise in}, MEASURED on the robot. Empty = the linkage below is used.
// It is empty since 19 Nov: the 17 Nov height table was made for a lift that rested 51 deg
// below level and turned 1 to 1 with the crank. With the rest pose at -33 deg and the link
// that table no longer fits. Fill this with 8
// or so tape measurements once the lift is built: {lift angle from dr4b::angle(), rise of the
// held Pin's bottom above its pickup height}.
inline std::vector<std::pair<double, double>> kLiftTable = {};
// Side view. Directions in deg, 0 = forward, 90 = up. CHECK both rest directions with an angle
// gauge on the built robot, or fill kLiftTable instead.
// 8 Dec: stage 2 (the long arm) is 12.5 in, 25 hole spaces, bars of 28 and 26 holes (Austin, 15 Dec: that is what is
// on the robot). It was 13.5 (27): the robot was oversize, and 1 in off this arm brings the claw 0.85 in back. It also
// puts the claw 0.53 in higher with the lift down and the top 0.9 in lower.
// kClawReachIn and kToggleUp below moved with it. MEASURE the built arm, pivot to pivot.
inline double kL1In = 11.0, kL2In = 12.5;     // stage lengths, hole to hole (22 and 25 holes)
// 19 Nov, Austin's CAD: the lift rests with stage 2's lower bars on the 4.35 in standoff on the
// crank axle. Stage 1 is then 33 deg below level and stage 2 32.17 deg below level (the two are
// 0.83 deg apart, re-meshed by 4 teeth). Lower carriage pivot above the tiles, with a = stage 1
// above level: h = 17.395 + 11.0 sin(a) + 12.5 sin(a + 0.83). 4.75 in folded, 38.77 in at a = 65.
// riseIn() and clawBackIn() below are that same linkage.
inline double kStage1RestDir = -147.0;        // tower pivot to middle pivot, lift on its stop (= -180 - kStage1FoldedDeg, keep the two in step)
inline double kStage2RestDir = -32.17;        // middle pivot to front pivot, lift on its stop
// Goal and object numbers. Heights from Austin, 18 Nov: Short (neutral) Goals 146.5 mm = 5.77 in,
// Tall (centre) Goal 222.7 mm = 8.77 in. Alliance Goal 3.25 in from the Goal CAD and the field
// drawing. No Pins are in any Goal at the start.
inline double kGoalTopIn[3] = {5.77, 3.25, 8.77};   // top of the Goal base: Short, Alliance, Tall
inline double kSeatIn[3] = {2.605, 0.085, 5.605};   // object bottom when seated in an empty Goal (top - 3.165 nest)
inline double kPitchIn = 3.32;                     // 6.49 tall, 3.165 nest. Check with a tape
inline double kObjTallIn = 6.49;                   // height of one Pin or Cup standing alone
inline double kUnitBelowPinIn = 0.0;   // both picked standing on the tiles at the same pose
inline double kClawBelowObjIn = 0.25;  // lowest claw part below the held object's bottom (ASSUMED)
inline double kDropClearIn = 0.9;      // gap between the claw underside and the stack top / Goal base at release.
                                       // Must be more than the lift settle error (kTolDeg x about 0.45 in per deg)
inline double kTopDeg = liftForCrankTurn(kTopMotorDeg / kMotorDegPerLiftDeg);   // 95.4 deg of lift angle at 387 motor deg (stage 1 is 65 deg above level at 394)

// Rise of the held object's bottom above its pickup height at lift angle th.
inline double riseIn(double th) {
    auto z = [](double t) {
        return kL1In * std::sin((kStage1RestDir - t) * M_PI / 180.0) +
               kL2In * std::sin((kStage2RestDir + t) * M_PI / 180.0);
    };
    return z(th) - z(0.0);
}
// How far the claw has moved BACK toward the robot at lift angle th. Both stages swing on
// arcs, so the higher the lift, the closer the robot has to stand to a Goal.
inline double clawBackIn(double th) {
    auto x = [](double t) {
        return kL1In * std::cos((kStage1RestDir - t) * M_PI / 180.0) +
               kL2In * std::cos((kStage2RestDir + t) * M_PI / 180.0);
    };
    return x(0.0) - x(th);
}
// Back of the lift (Austin's CAD, 19 Nov): how far behind the robot origin the rear end of the
// upper stage 1 bar is at lift angle th. Folded it is 10.27 in, 1.72 in past the frame (8.55), so
// the LIFT touches a wall before the frame does. It grows to 12.0 in as stage 1 comes level.
// Returns 0 once the stage 1 middle joint is above the wall top and the lift passes over the wall.
inline double kTowerAheadIn = 0.487;    // stage 1 tower pivots ahead of the robot origin
inline double kBarEndIn = 12.5;         // tower pivot to the rear end of the upper stage 1 bar (11.0 + 1.5 past the middle pivot)
inline double kBarHalfIn = 0.5;         // half the height of that bar
inline double kLowPivotUpIn = 11.875;   // lower stage 1 tower pivot above the tiles
inline double kWallTopIn = 11.58;       // top of the field wall (field CAD, CHECK on a real field)
inline double rearIn(double th) {
    const double a = (kStage1FoldedDeg + th) * M_PI / 180.0;
    if (kLowPivotUpIn + kL1In * std::sin(a) - kBarHalfIn >= kWallTopIn) return 0.0;
    return kBarEndIn * std::cos(a) + kBarHalfIn * std::fabs(std::sin(a)) - kTowerAheadIn;
}
// Gravity load on the lift motors at lift angle a, as a share of the heaviest
// angle. The load follows how far the claw rises per lift degree, which both
// stages set (stage 1 rests 51 deg below level, stage 2 25, and L2 > L1), so the
// peak is between where the two stages are level, not where stage 1 is level.
// Assumes the claw end carries most of the weight.
inline double gravityShare(double a) {
    // rise per degree of CRANK, which is what the motors feel through the link
    auto slope = [](double t) {
        return (riseIn(t + 0.5) - riseIn(t - 0.5)) / std::max(0.2, crankTurnForLift(t + 0.5) - crankTurnForLift(std::max(0.0, t - 0.5)));
    };
    static const double peak = [&] {
        double m = 0.0;
        for (double t = 0.0; t <= 140.0; t += 1.0) m = std::max(m, slope(t));
        return m;
    }();
    return slope(a) / peak;
}
// Angle that puts the bottom of a held Pin at heightIn. NAN if out of reach.
inline double angleForPinBottom(double heightIn) {
    if (std::isnan(heightIn)) return NAN;
    if (kLiftTable.size() < 2) {
        const double top = std::isnan(kTopDeg) ? 100.0 : kTopDeg;
        if (heightIn < 0.0 || heightIn > riseIn(top)) return NAN;
        double lo = 0.0, hi = top;
        for (int i = 0; i < 50; ++i) {
            const double m = 0.5 * (lo + hi);
            (riseIn(m) < heightIn ? lo : hi) = m;
        }
        return 0.5 * (lo + hi);
    }
    const auto& t = kLiftTable;
    for (size_t i = 1; i < t.size(); ++i) {
        const double h0 = t[i - 1].second, h1 = t[i].second;
        if ((heightIn - h0) * (heightIn - h1) <= 0.0 && h1 != h0)
            return t[i - 1].first + (heightIn - h0) / (h1 - h0) * (t[i].first - t[i - 1].first);
    }
    return NAN;
}
// Angle to release an object on a Goal that already holds `objectsOnGoal`
// objects (Pins and Cups both count, a Cup+Pin is 2). NAN if not calibrated or
// above kTopDeg.
inline double levelAngle(Goal g, int objectsOnGoal, Held held) {
    if (std::isnan(kSeatIn[g]) || std::isnan(kPitchIn)) return NAN;
    const double below = held == kCupPin ? kUnitBelowPinIn : 0.0;
    if (std::isnan(below)) return NAN;
    // What the claw has to clear on the way in: the top of the stack already on the
    // Goal, or the Goal base when it is empty. The object is released just above
    // that and drops the rest of the way (kObjTallIn - kPitchIn onto a stack).
    double top = objectsOnGoal > 0 ? kSeatIn[g] + (objectsOnGoal - 1) * kPitchIn + kObjTallIn
                                   : kSeatIn[g] - kClawBelowObjIn;
    if (objectsOnGoal == 0 && !std::isnan(kGoalTopIn[g])) top = std::max(top, kGoalTopIn[g]);
    const double h = top + kClawBelowObjIn + kDropClearIn + below;
    const double a = angleForPinBottom(h);
    if (!std::isnan(kTopDeg) && a > kTopDeg) return NAN;
    return a;
}
inline void toLevel(Goal g, int objectsOnGoal, Held held) { to(levelAngle(g, objectsOnGoal, held)); }

// Driver lift stages. Stage k (1, 2, ...) is the release height for the k-th object
// on a Short or Alliance Goal, so k - 1 objects are already on it. They come from the
// same stacking model as the skills route and stop where the lift runs out.
// kDriverStageMotorDeg: the M number off the controller at each stage, read on the robot with
// the lift driven there by hand. When it has values they are used as they are, no model.
inline std::vector<double> kDriverStageMotorDeg = {};
inline const std::vector<double>& driverStages() {
    static const std::vector<double> stages = [] {
        std::vector<double> v;
        for (double m : kDriverStageMotorDeg) v.push_back(liftForCrankTurn(m / kMotorDegPerLiftDeg));
        if (!v.empty()) return v;
        for (int n = 0; n < 20; ++n) {
            const double a = levelAngle(kShortGoal, n, kCupPin);
            if (std::isnan(a)) break;
            v.push_back(a);
        }
        return v;
    }();
    return stages;
}

// Prints every level for every Goal (bare Pin and Cup+Pin) until the lift runs
// out, so the limit is whatever the lift can reach.
inline void printLevels() {
    const char* name[3] = {"Short", "Alliance", "Tall"};
    for (int g = 0; g < 3; ++g)
        for (int n = 0; n < 20; ++n) {
            const double ap = levelAngle(static_cast<Goal>(g), n, kPin);
            const double au = levelAngle(static_cast<Goal>(g), n, kCupPin);
            if (std::isnan(ap) && std::isnan(au)) {
                std::printf("[levels] %s max %d objects already on the Goal\n", name[g], n - 1);
                break;
            }
            std::printf("[levels] %s, %2d on Goal, Pin %6.1f deg, Cup+Pin %6.1f deg\n", name[g], n, ap, au);
        }
}

// The route's placements, as (objects already on that Goal, what is held).
// Loader loads and diagonal floor objects are Cup+Pin, the preload and the two
// last Loader objects are bare Pins.
inline void computeRouteTargets() {
    const std::pair<int, Held> sh[4] = {{0, kPin}, {1, kCupPin}, {3, kCupPin}, {5, kCupPin}};
    const std::pair<int, Held> al[5] = {{0, kPin}, {1, kCupPin}, {3, kCupPin}, {5, kCupPin}, {7, kCupPin}};
    const std::pair<int, Held> ta[5] = {{0, kPin}, {1, kCupPin}, {3, kCupPin}, {5, kCupPin}, {7, kCupPin}};
    for (int i = 0; i < 4; ++i) kShort[i] = levelAngle(kShortGoal, sh[i].first, sh[i].second);
    for (int i = 0; i < 5; ++i) kAlliance[i] = levelAngle(kAllianceGoal, al[i].first, al[i].second);
    for (int i = 0; i < 5; ++i) kTall[i] = levelAngle(kTallGoal, ta[i].first, ta[i].second);
    for (int i = 0; i < 2; ++i) kAlliance2[i] = levelAngle(kAllianceGoal, al[i].first, al[i].second);
    printLevels();
}
}  // namespace dr4b

// ============================================================ Toggle spinner
// Two 5.5 W motors on the 45 deg braces chain-drive a paddle at the top front of
// the robot (final CAD: 8T to 18T, paddle axis 13.0 in up, on the right; the left
// one is not assembled in the CAD). It works from the FRONT only. The long end of
// the paddle reaches the Toggle with the front rails 0.8 to 1.4 in from the wall,
// and inside 0.92 the short end hits it too. Closer than 0.78 the chain jams on
// the Toggle. Before a run park the paddle with its long end pointing BACK:
// flip() turns whole turns, so it ends where it started.
namespace toggle {
// How far the front rails stand from the wall while the paddle spins. ONE number for skills and every match auton.
// 1.08 is for the CAD paddle (it works from 0.8 to 1.4). 17 Dec: the built paddle is longer and would hit the wall
// from there. MEASURE: drive at a Toggle, find where Y turns it without the paddle touching the wall, and put the
// gap between the front rails and the wall here.
// 2.7 = ESTIMATE, not tried: Austin measured the built paddle at 3.5 in (long end) and 1.5 in (short end) from its
// axle, the CAD one is 1.85 and 1.36. Standing 1.65 in further back puts the long tip where the CAD tip reached.
// 2.9 (17 Dec): simulated with the built paddle, the long end stalls on the top of the wall from 2.7 in (29 of 32
// runs) and works from 2.85 to 2.95. That rests on CAD heights and the window is only 0.1 in wide: MEASURE it.
// 1.9 (17 Dec, FIRST RUN ON THE FIELD): from 2.9 the paddle was very close but about 1 in short of the Toggle.
// The simulated window (2.85 to 2.95) was wrong, the field decides.
inline double kGapIn = 1.9;
inline double kMotorTurnsPerPaddleTurn = 18.0 / 8.0;   // CHECK the real sprockets
inline double kFlipTurns = 2.0;   // paddle turns per skills visit (TUNE until the Toggle ends red; yellow to red is 2 steps)
inline int kRpm = 200;            // 5.5 W motor speed. Flip the port signs if it spins the wrong way
inline double kFlipReturnTurns = 1.75;   // flip() hands back control once the paddle has turned this far and lets it park
                                        // by itself while the robot backs away. The second strike is at 1.44 to 1.54 turns.
                                        // Set it to kFlipTurns to wait for the whole spin again
inline arc::MotorGroup& motors() {   // toggleMotors in main.cpp. The driver spins them there, on Y
    static const bool held = (toggleMotors.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD), true);  // a stopped paddle stays parked
    (void)held;
    return toggleMotors;
}
// Skills. Spins the paddle kFlipTurns turns and waits for it (at most twice the expected time).
inline void flip() {
    const double deg = kFlipTurns * kMotorTurnsPerPaddleTurn * 360.0;
    motors().set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES);
    motors().tare_position_all();
    motors().move_relative(deg, kRpm);
    const auto end = pros::millis() + static_cast<uint32_t>(2000.0 * std::fabs(deg) / (kRpm * 6.0)) + 200;
    const double early = std::max(0.0, kFlipTurns - kFlipReturnTurns) * kMotorTurnsPerPaddleTurn * 360.0;
    // Every motor that answers has to finish. The two are not linked, so the loaded one lags.
    auto done = [&] {
        for (double p : motors().get_position_all())
            if (std::isfinite(p) && std::fabs(p - deg) > 15.0 + early) return false;
        return true;
    };
    while (pros::millis() < end && !done()) pros::delay(10);
    if (early <= 0.0) motors().brake();   // returned early: the motor runs on to its target and holds there
    const auto pos = motors().get_position_all();
    std::printf("[t %5.2f] toggle spun L %.0f R %.0f of %.0f motor deg\n", skills::elapsedMs() / 1000.0,
                pos.size() > 0 ? pos[0] : NAN, pos.size() > 1 ? pos[1] : NAN, deg);
}
}  // namespace toggle

// =============================================================== roller claw
namespace rclaw {
// 16 Dec: the claw distance sensor is NOT on the robot (hardware). With false nothing reads port 3: every grab
// runs on its timer (confirmGrip waits its full time and counts as held), floor creeps drive their full length,
// and L1 never stops by itself. Set true once the sensor is wired, nothing else has to change.
inline bool kSensorFitted = false;
inline double kSeesObjectMm = NAN;  // claw sensor reading with a Cup/Pin in the throat (MEASURE)
inline int kHoldMv = 0;             // small inward voltage that keeps the grip. 0 = motor HOLD brake (tune)
inline int kReleaseMs = 300;        // outtake time to drop the object (start value, tune). 0 would drop nothing

inline arc::MotorGroup& motor() {
    static const bool braked = (clawRollers.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD), true);  // a stopped roller keeps the grip
    (void)braked;
    return clawRollers;
}
// Claw motor counter (17 Dec): degrees the claw motor has turned since the program started, + = the L1 direction.
inline double motorDeg() {
    static const bool units = (clawRollers.set_encoder_units_all(pros::E_MOTOR_ENCODER_DEGREES), clawRollers.tare_position_all(), true);
    (void)units;
    return lift_ctrl::meanFinite(clawRollers.get_position_all());
}
inline pros::Distance& sensor() { return clawSensor; }
// DRIVER: L1 stops pulling in once the claw sensor reads under this, so the rollers do not keep
// grinding on an object that is already in. STARTING VALUE, not measured: read the empty claw and
// the claw with an object off the controller (C on line 2) and set this halfway between the two.
// NAN = L1 never stops by itself. Autons do not use it, they learn their own value from the preload.
inline double kDriverStopMm = NAN;   // OFF for now (15 Dec) while the sensor position is tuned. It was 62.0: a Pin pulled fully in read 47 mm, plus 15
inline bool driverHasObject() {
    if (!kSensorFitted || std::isnan(kDriverStopMm)) return false;
    const int mm = sensor().get();
    return mm > 0 && mm < kDriverStopMm;
}
inline bool hasObject() {
    if (!kSensorFitted || std::isnan(kSeesObjectMm)) return false;
    const int mm = sensor().get();
    return mm > 0 && mm < kSeesObjectMm;
}
inline void hold() {
    if (kHoldMv == 0) motor().brake();
    else motor().move_voltage(kHoldMv);
}
// ---- The claw is a PINCH claw (Austin, 17 Dec, at the competition): one motor opens and closes it.
// + (the L1 direction) OPENS, - (L2) CLOSES. From fully open to closed on an object the motor turns 98 deg, and
// past that it grabs too tight. Before today this code drove it like rollers, with the directions the other way
// round: release() CLOSED the claw, so no auton could let go of anything.
// Where the claw is when the program starts varies, so the open end is found by itself: every time the claw is
// opened it runs until it stops on its open stop, and that spot is the zero. From then on closing goes to exactly
// kTravelDeg from it and no further. Until it has been opened once, closing is gentle and stops when it meets
// something.
inline double kTravelDeg = 129.0;    // motor deg, fully open -> as far as closing may go. Austin, 17 Dec: 98 measured at first,
                                     // then 106, then 126 (too far), 110. With the zero now taken after the claw has settled
                                     // on its open stop, 110 no longer gripped: 125, then 129
inline int kOpenMv = 8000;           // opening, it ends on the open stop
inline int kBlindCloseMv = 5000;     // closing before the open end is known
inline bool homed = false;           // the open end has been found
inline double openDeg = 0.0;         // counter value there
inline std::uint32_t openSince = 0, closeSince = 0, stoppedAt = 0;
inline double speedRpm() { return std::fabs(lift_ctrl::meanFinite(clawRollers.get_actual_velocity_all())); }
// Call every loop while the claw should open. True once it is on its open stop.
inline bool driveOpen() {
    closeSince = 0;
    if (openSince == 0) openSince = pros::millis();
    if (stoppedAt != 0 || (pros::millis() - openSince > 200 && speedRpm() < 6.0)) {
        // On the stop. 17 Dec: the zero was taken while the motor was still pushing on the stop, where the claw is
        // sprung a few degrees past where it sits at rest. Measured from the resting position the close then came
        // out 102 deg and not 110. So: stop pushing, let it settle for 150 ms, THEN take the zero.
        if (stoppedAt == 0) stoppedAt = pros::millis();
        if (pros::millis() - stoppedAt < 150) { motor().move_voltage(0); return false; }   // no power, no hold: let it settle back
        motor().brake();
        // The zero only ever moves toward MORE open. After an auton it had moved the other way (the claw
        // stopped short of its open stop once, on the object or on the time limit), and every close after that
        // went too far. The real open stop is the most open the claw has rested at.
        const double p = motorDeg();
        if (!homed || p > openDeg) {
            std::printf("[claw] open stop at %.0f motor deg%s\n", p, homed ? " (was less open)" : "");
            openDeg = p;
        }
        homed = true;
        return true;
    }
    motor().move_voltage(kOpenMv);
    return false;
}
// Call every loop while the claw should close.
inline void driveClose() {
    openSince = stoppedAt = 0;
    if (homed) {
        // Driven here, not left to the motor's own position hold: that one stopped 8 deg short against the grip
        // (102 of 110, 17 Dec). Full power until 12 deg are left, then down to 3.5 V, and a hold once it is there.
        const double left = motorDeg() - (openDeg - kTravelDeg);   // deg still to close
        if (left <= 0.5) motor().brake();
        else motor().move_voltage(-static_cast<int>(std::clamp(1000.0 * left, 3500.0, 12000.0)));
        return;
    }
    if (closeSince == 0) closeSince = pros::millis();
    if (pros::millis() - closeSince > 150 && speedRpm() < 8.0) motor().brake();
    else motor().move_voltage(-kBlindCloseMv);
}
// Neither: stay where it is
inline void idle() { openSince = closeSince = stoppedAt = 0; hold(); }
// Opens all the way and waits for it (at most maxMs). Leaves the open stop known, so every close after it is
// measured from the real stop.
inline void openFully(int maxMs = 900) {
    openSince = stoppedAt = 0;
    const auto end = pros::millis() + maxMs;
    while (pros::millis() < end && !driveOpen()) pros::delay(10);
    motor().brake();
    openSince = stoppedAt = 0;
}
// Opens in the background, at most 900 ms
inline void openInBackground() {
    pros::Task([] {
        openSince = stoppedAt = 0;
        const auto end = pros::millis() + 900;
        while (pros::millis() < end && !driveOpen()) pros::delay(10);
        motor().brake();
        openSince = 0;
    }, "claw-open");
}
// Start of an auton: squeeze what is in the claw, in the background, then hold it. The open end is not known yet at
// that point, so this is by time and voltage, not by degrees.
inline int kGripMv = 8000, kGripMs = 300;
inline void gripTight() {
    pros::Task([] {
        motor().move_voltage(-kGripMv);
        pros::delay(kGripMs);
        motor().brake();
    }, "claw-grip");
}
// Autons. intake() was "rollers on" for the drive in: for a pinch claw that is "open, ready for the object".
inline void intake() { openInBackground(); }
inline void release() {
    std::printf("[t %5.2f] release\n", skills::elapsedMs() / 1000.0);
    openInBackground();
}
// The grab: closes for timeoutMs, then holds. With the claw sensor fitted it returns as soon as the object is seen.
inline bool confirmGrip(int timeoutMs) {
    const auto end = pros::millis() + timeoutMs;
    while (pros::millis() < end && !hasObject()) { driveClose(); pros::delay(10); }
    closeSince = 0;
    hold();
    const bool ok = hasObject();
    std::printf("[t %5.2f] grip %s\n", skills::elapsedMs() / 1000.0, ok ? "ok" : "NOT SEEN");
    return ok;
}
// Floor grabs. Started at the beginning of the slow creep toward a standing
// Cup+Pin. Cancels the drive motion the moment the Cup is in the throat, so the
// robot never keeps pushing a Cup it has already reached (that is what tips them).
inline void stopDriveOnObject(int timeoutMs) {
    if (!kSensorFitted) return;   // nothing to watch, the creep drives its full length
    pros::Task([timeoutMs] {
        pros::delay(30);  // let the motion start
        const auto end = pros::millis() + timeoutMs;
        while (pros::millis() < end && chassis.isInMotion()) {
            if (hasObject()) { chassis.cancelMotion(); std::printf("[claw] object seen, creep stopped\n"); return; }
            pros::delay(10);
        }
    }, "claw-stop");
}
}  // namespace rclaw

// ================================================================= field map
// Everything a low distance beam can hit before the wall. Structures plus every
// Cup that starts standing (Cups the route collects stay listed, which only
// makes the check stricter). ATTICUS tile coordinates scaled by 140.41/144.
namespace field {
constexpr double kScale = 140.41 / 144.0;
constexpr double kHalf = 140.41 / 2.0;
struct Obstacle { double x, y, r; };
constexpr Obstacle fromAtticus(double xf, double yf, double r) { return {(yf - 72.0) * kScale, (72.0 - xf) * kScale, r}; }
constexpr double kGoalR = 3.22, kLoaderR = 3.06, kCupR = 1.58;
constexpr Obstacle kObstacles[] = {
    fromAtticus(24, 96, kGoalR),
    fromAtticus(48, 120, kGoalR),
    fromAtticus(96, 24, kGoalR),
    fromAtticus(120, 48, kGoalR),
    fromAtticus(72, 72, kGoalR),
    fromAtticus(24, 48, kGoalR),
    fromAtticus(48, 24, kGoalR),
    fromAtticus(96, 120, kGoalR),
    fromAtticus(120, 96, kGoalR),
    fromAtticus(1.87, 11.7, kLoaderR),
    fromAtticus(1.87, 132.3, kLoaderR),
    fromAtticus(142.13, 11.7, kLoaderR),
    fromAtticus(142.13, 132.3, kLoaderR),
    fromAtticus(44.84, 1.58, kCupR),
    fromAtticus(48, 1.58, kCupR),
    fromAtticus(51.16, 1.58, kCupR),
    fromAtticus(92.84, 1.58, kCupR),
    fromAtticus(96, 1.58, kCupR),
    fromAtticus(99.16, 1.58, kCupR),
    fromAtticus(44.84, 142.42, kCupR),
    fromAtticus(48, 142.42, kCupR),
    fromAtticus(51.16, 142.42, kCupR),
    fromAtticus(92.84, 142.42, kCupR),
    fromAtticus(96, 142.42, kCupR),
    fromAtticus(99.16, 142.42, kCupR),
    fromAtticus(1.58, 44.84, kCupR),
    fromAtticus(1.58, 48, kCupR),
    fromAtticus(1.58, 51.16, kCupR),
    fromAtticus(1.58, 92.84, kCupR),
    fromAtticus(1.58, 96, kCupR),
    fromAtticus(1.58, 99.16, kCupR),
    fromAtticus(142.42, 44.84, kCupR),
    fromAtticus(142.42, 48, kCupR),
    fromAtticus(142.42, 51.16, kCupR),
    fromAtticus(142.42, 92.84, kCupR),
    fromAtticus(142.42, 96, kCupR),
    fromAtticus(142.42, 99.16, kCupR),
    fromAtticus(24, 120, kCupR),
    fromAtticus(48, 96, kCupR),
    fromAtticus(96, 48, kCupR),
    fromAtticus(120, 24, kCupR),
    fromAtticus(24, 24, kCupR),
    fromAtticus(48, 48, kCupR),
    fromAtticus(96, 96, kCupR),
    fromAtticus(120, 120, kCupR),
    fromAtticus(72, 96, kCupR),
    fromAtticus(96, 72, kCupR),
    fromAtticus(72, 48, kCupR),
    fromAtticus(48, 72, kCupR),
};
}  // namespace field

// ===================================================== distance localization
// Two ways the wall sensors correct odometry (vertical wheel + IMU, no
// horizontal wheel, so sideways slip is invisible to odometry).
//
// 1. Stop resets, localizer.applyImmediateCorrectionAuto(). ATTICUS emits this
//    at every Loader and lane-Goal stop. Samples all sensors together in the
//    background while the robot is parked, then writes the corrected axis.
// 2. Continuous tracking, localizer.startContinuous(). Every 25 ms, any sensor
//    that sees a wall square-on, in range, clear of the map, and is not moving
//    along its own beam nudges its axis toward the wall reading. On the x = 24
//    lanes and the Loader approaches this fixes the sideways drift a horizontal
//    wheel would have caught.
//
// A reading is used only if the beam is within the skew limit of a wall
// normal, the predicted beam clears every Goal, Loader and standing Cup (with a
// cone margin), the samples agree, and it matches odometry within the gate.
// Heading always comes from the IMU, or from squaring a bumper on a wall.
inline pros::Distance& distFront() { return frontDist; }
inline pros::Distance& distLeft() { return leftDist; }
inline pros::Distance& distRight() { return rightDist; }

// ROBOT ORIGIN. Every robot-relative distance here and in gen_route.py is measured from
// the middle of the TRACTION wheel axle, not from the middle of the frame. The robot
// turns about its traction wheels, and odometry (one tracking wheel + IMU) follows
// exactly that point. Final CAD: it is 1.5 in ahead of the frame centre, so the front
// rail ends are 6.5 in ahead of it and the back of the frame 8.55 in behind it.
// The plate between the front rails has a V notch: a Goal base slides in until the Goal
// centre is 4.75 in from the origin. gen_route.py reads kL1In, kL2In, the rest directions
// and the stacking numbers from THIS file to give every stack level its own Goal stop,
// so regenerate the route after changing any of them.
struct DistanceMount {
    pros::Distance* dev;
    double rightIn, forwardIn;  // from the robot origin, the traction axle centre (MEASURE)
    double angleDeg;            // 0 = forward, 90 = right, -90 = left
    double biasIn;              // true distance minus reading (CALIBRATE)
};

class WallLocalizer {
  public:
    // stop resets (start values)
    double kGateIn = 3.0, kRecoveryGateIn = 8.0, kTrustRangeIn = 8.0;
    double kMaxRangeIn = 24.0, kMaxSkewDeg = 8.0, kMaxSpreadIn = 0.5;
    double kMoveTolIn = 0.3, kMoveTolDeg = 1.0;
    int kSamples = 4, kSamplePeriodMs = 30;
    // A move ends while the robot can still roll at up to the 6 in/s velocity exit.
    // Wait (at most kStillWaitMs) for it to be nearly stopped before sampling, so
    // the readings and the pose they are checked against describe the same spot.
    double kStillSpeedIn = 1.0, kStillTurnDeg = 5.0;
    int kStillWaitMs = 150;
    // continuous tracking (start values)
    double kContGateIn = 2.0, kContAlpha = 0.15, kContMaxStepIn = 0.15;
    double kContSkewDeg = 6.0, kContMaxBeamSpeed = 8.0, kContMaxTurnRate = 30.0;
    int kContPeriodMs = 25;
    // shared
    double kConeHalfDeg = 15.0;
    // Readings closer than this are not trusted (V5 sensor is least accurate right at
    // the face, same 2 in floor as ozzymcg's Advanced-Distance-Sensor-Reset-Command)
    double kMinRangeIn = 2.0;
    // wall squaring
    int kSquareMv = 3000;
    // Robot origin (traction axle) to the part that touches the wall (MEASURE). Final CAD: 6.50
    // to the front rail ends, 8.55 at the back of the FRAME (1x1 angles). The low lift sticks out
    // past that, see backBumperIn(). The front can NOT square at the Toggle, the spinner hits it first.
    double kFrontBumperIn = 6.50, kBackBumperIn = 8.55;   // CAD values, CHECK with a tape
    // What touches a wall behind the robot right now: the frame, or the back of the lift while it
    // is low (10.27 in folded, 10.88 at kCarry). NAN when kBackBumperIn or the lift angle is.
    double backBumperIn() const {
        const double lift = dr4b::rearIn(dr4b::angle());
        return std::isnan(lift) ? NAN : std::max(kBackBumperIn, lift);
    }
    // After the push the IMU heading must be this close to the wall heading, or the
    // robot hit the wall at an angle (or is lost) and nothing is snapped. The IMU is
    // the only judge, so a square robot whose IMU is itself further off than this is
    // skipped too. Watch for "[square] SKIPPED" and calibrate the IMU scales first.
    double kSquareMaxSkewDeg = 10.0;
    // Still driving this fast at the end of the push = never reached the wall
    // (simulated: 9 to 11 in/s pushing on open tiles, under 5 against the wall).
    double kSquareMaxSpeedIn = 6.0;
    // Mounts (MEASURE rightIn / forwardIn from the robot origin, the traction axle centre, CALIBRATE
    // biasIn). A mount with any NAN is ignored, so nothing corrects until filled.
    DistanceMount mounts[3] = {
        // planned from the CAD (robot origin to sensor face), re-measure after mounting
        {&distFront(), 5.71, 6.25, 0.0, NAN},   // front, right outer rail front end, 4.5 in up
        // Sides, AS BUILT (Austin's drawing, 19 Nov): flat on the outer face of each tower, centred on
        // the tower fore and aft, window 6.6 in above the tiles, no spacer. The tower is 1.49 to 2.49 in
        // ahead of the frame centre (final CAD), so its middle is 0.49 in AHEAD of the traction axle.
        // The plan was 1.0 in behind the axle: from further forward than 0.1 the beam to the red wall
        // passes close to the wall stack Cups at the lane Goal stops and those fixes are rejected.
        // rightIn is the tower face (4.25) plus the sensor. calib::run() measures the offset along the
        // beam (biasIn), so only forwardIn has to be right here.
        {&distLeft(), -4.96, 0.49, -90.0, -0.64},  // left tower outer face, 6.6 in up. biasIn MEASURED 16 Dec, one run
        {&distRight(), 4.96, 0.49, 90.0, 1.10},   // right tower outer face, 6.6 in up, chain 0.18 in outside it. biasIn MEASURED 16 Dec, one run
    };
    bool verbose = true;

    // ---------------- stop reset
    void applyImmediateCorrectionAuto() {
        bool expected = false;
        if (!busy_.compare_exchange_strong(expected, true)) return;
        pros::Task([this] { runStopReset(); busy_ = false; }, "wall-reset");
    }

    // Same as above, named differently so ATTICUS keeps it where it is placed
    // in a node's action list instead of moving it to the node arrival.
    void resetNow() { applyImmediateCorrectionAuto(); }
    bool busy() const { return busy_; }   // a stop reset is still sampling

    // ---------------- continuous tracking
    void startContinuous() {
        if (contStarted_) return;
        contStarted_ = true;
        pros::Task([this] { runContinuous(); }, "wall-track");
    }
    void pauseContinuous(bool p) { contPaused_ = p; }

    // ---------------- bumper squaring. backwards = push the back bumper.
    void beginSquare(bool backwards) {
        pauseContinuous(true);
        chassis.cancelAllMotions();
        const int mv = backwards ? -kSquareMv : kSquareMv;
        leftDrive.move_voltage(mv);
        rightDrive.move_voltage(mv);
    }
    // wallHeadingDeg is the robot heading when square (0 = facing the red wall,
    // 180 = back on the red wall). Snaps heading, and the axis normal to that
    // wall if the bumper offset is measured.
    void endSquare(double wallHeadingDeg, bool backwards) {
        const arc::Pose v = arc::getSpeed();   // while still pushing
        leftDrive.move_voltage(0);
        rightDrive.move_voltage(0);
        pros::delay(20);
        const arc::Pose p = chassis.getPose();
        const double skew = std::remainder(p.theta - wallHeadingDeg, 360.0);
        const double speed = std::hypot(v.x, v.y);
        if (!(std::fabs(skew) <= kSquareMaxSkewDeg) || !(speed <= kSquareMaxSpeedIn)) {
            pauseContinuous(false);
            std::printf("[square] SKIPPED, heading %.1f is %.1f deg off the wall, speed %.1f in/s\n", p.theta, skew, speed);
            return;
        }
        double x = p.x, y = p.y;
        const double bumper = backwards ? backBumperIn() : kFrontBumperIn;
        // direction the bumper faces (toward the wall)
        const double wallDir = std::fmod(wallHeadingDeg + (backwards ? 180.0 : 0.0), 360.0);
        const int k = static_cast<int>(std::lround(wallDir / 90.0)) & 3;
        if (!std::isnan(bumper)) {
            const double c = field::kHalf - bumper;
            if (k == 0) y = c; else if (k == 1) x = c; else if (k == 2) y = -c; else x = -c;
        }
        chassis.setPose(x, y, wallHeadingDeg);
        pauseContinuous(false);
        if (verbose) std::printf("[square] heading %.1f -> %.1f, pose (%.2f, %.2f)\n", p.theta, wallHeadingDeg, x, y);
    }

    // ---------------- close on a wall by the front sensor
    // Robot facing a wall, within 8 in of it. Reads the front sensor, then creeps on the
    // tracking wheel until the part frontIn ahead of the robot origin is gapIn from the
    // wall. The wall itself sets the distance, so odometry drift and the turn before it
    // drop out. Progress is counted at the sensor, which sits beside the Toggle paddle,
    // so a small yaw while creeping drops out too. A reading that is already too close
    // backs the robot out. An uncalibrated sensor is used raw. With no reading at all it
    // uses the odometry distance to the wall. Returns false if it ended over 0.25 in off.
    int kCloseMv = 3000;          // creep voltage (TUNE: must start the robot rolling)
    int kCloseSlowMv = 1800;      // voltage over the last inch. It is raised by itself if the robot stalls
    double kCloseLeadIn = 0.20;   // cut the motors this far early, the robot rolls on a little (TUNE from the [close] line)
    double kCloseFixIn = 0.08;    // ended further than this from the target: a short nudge back (or on)
    int kCloseFixes = 3;          // at most this many nudges. With one, 12 of 63 simulated runs still ended 0.09 to 0.12 in off
                                  // and knew it, and the one that was also read 0.2 in wrong missed the Toggle (80 points)
    int kCloseSamples = 12;       // front sensor readings for the wall distance (median), 0.36 s. With 6 the reading itself was
                                  // 0.2 in off in 2 of 64 simulated runs (3 mm of sensor noise) and the Toggle was missed in 1.
                                  // With 12 and kCloseFixes 3: 128 of 128 runs strike twice, gap at the paddle 0.95 to 1.28 in
    bool closeToWall(double frontIn, double gapIn, int timeoutMs = 1500) {
        pauseContinuous(true);
        chassis.cancelAllMotions();
        Sample s[3];
        sampleAll(s, kCloseSamples);
        const arc::Pose p0 = chassis.getPose();
        const DistanceMount& m = mounts[0];
        const bool uncal = std::isnan(m.biasIn);
        const double d = s[0].med + (uncal ? 0.0 : m.biasIn);
        double range = NAN;
        const char* how = uncal ? "front sensor UNCALIBRATED (bias 0)" : "front sensor";
        if (std::isfinite(p0.x) && std::isfinite(p0.y) && std::isfinite(p0.theta) && !std::isnan(m.forwardIn)) {
            // 16 Dec: with the lift up the front sensor read 0.04 and 0.07 in facing a wall 5 to 8 in away
            // (something of the robot is in its beam). The sensor cannot read under 0.8 in, so a reading
            // that small is not the wall: go by the odometry instead of stopping where the robot stands.
            if (m.dev && s[0].spread <= kMaxSpreadIn && d <= kTrustRangeIn && s[0].med > 0.5) {
                range = d;
            } else if (!std::isnan(m.rightIn)) {
                DistanceMount g = m;
                g.biasIn = 0.0;
                double cs, sign, ux, uy; int axis;
                if (beamToWall(p0, g, kMaxSkewDeg, kMaxRangeIn, range, cs, axis, sign, ux, uy)) how = "ODOMETRY, no front sensor reading";
                else range = NAN;
            }
        }
        if (!std::isfinite(range)) {
            pauseContinuous(false);
            std::printf("[close] SKIPPED, no wall in front by sensor or odometry\n");
            return false;
        }
        const double travel = range - (frontIn - m.forwardIn) - gapIn;   // + = forward
        const double dir = travel >= 0.0 ? 1.0 : -1.0, th = p0.theta * M_PI / 180.0;
        const double side = std::isnan(m.rightIn) ? 0.0 : m.rightIn;
        // forward progress of the sensor point: clockwise yaw moves a point on the right backwards
        auto progress = [&](const arc::Pose& p) {
            return ((p.x - p0.x) * std::sin(th) + (p.y - p0.y) * std::cos(th) -
                    side * std::sin((p.theta - p0.theta) * M_PI / 180.0)) * dir;
        };
        const auto was = leftDrive.get_brake_mode();
        leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
        rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
        const auto end = pros::millis() + timeoutMs;
        double gone = 0.0, lastGone = 0.0;
        auto lastMove = pros::millis();
        int boost = 0;
        while (pros::millis() < end) {
            gone = progress(chassis.getPose());
            const double left = std::fabs(travel) - kCloseLeadIn - gone;
            if (left <= 0.0) break;
            if (gone > lastGone + 0.02) { lastGone = gone; lastMove = pros::millis(); }
            else if (pros::millis() - lastMove > 100) { boost += 200; lastMove = pros::millis(); }   // stalled, push harder
            const int mv = static_cast<int>(dir * std::min(6000, (left > 1.0 ? kCloseMv : kCloseSlowMv) + boost));
            leftDrive.move_voltage(mv);
            rightDrive.move_voltage(mv);
            pros::delay(5);
        }
        leftDrive.brake();
        rightDrive.brake();
        pros::delay(120);
        gone = progress(chassis.getPose());
        double off = travel - gone * dir;   // + = stopped short of the target
        // One nudge when it ended more than kCloseFixIn off. The robot rolls 0.1 to 0.25 in past the
        // cut-off, and the Toggle paddle's window is only 0.6 in wide. Simulated: 1 run in 30 ended
        // so close that both paddle ends struck and the Toggle finished on the wrong colour.
        int fboost = 0;   // kept from one nudge to the next: a nudge that never got the robot rolling starts the next one harder
        for (int fix = 0; fix < kCloseFixes && std::fabs(off) > kCloseFixIn; ++fix) {
            const double fdir = off > 0.0 ? 1.0 : -1.0, from = gone * dir, need = std::fabs(off) - 0.05;
            const auto fixEnd = pros::millis() + 300;
            double lastAt = from;
            auto lastT = pros::millis();
            while (pros::millis() < fixEnd) {
                const double at = progress(chassis.getPose()) * dir;   // forward travel since the start
                if ((at - from) * fdir >= need) break;
                if (std::fabs(at - lastAt) > 0.02) { lastAt = at; lastT = pros::millis(); }
                else if (pros::millis() - lastT > 60) { fboost += 200; lastT = pros::millis(); }
                const int mv = static_cast<int>(fdir * std::min(4000, kCloseSlowMv + fboost));
                leftDrive.move_voltage(mv);
                rightDrive.move_voltage(mv);
                pros::delay(5);
            }
            leftDrive.brake();
            rightDrive.brake();
            pros::delay(80);
            gone = progress(chassis.getPose());
            off = travel - gone * dir;
        }
        leftDrive.set_brake_mode_all(was);
        rightDrive.set_brake_mode_all(was);
        leftDrive.brake();   // again, so the restored mode (HOLD during a Toggle visit) takes hold
        rightDrive.brake();
        const bool ok = std::fabs(off) <= 0.25;
        pauseContinuous(false);
        std::printf("[close] %s read %.2f in, moved %.2f of %.2f in, gap now about %.2f%s\n", how, range, gone * dir, travel,
                    gapIn + off, ok ? "" : ", OFF TARGET");
        return ok;
    }

    // Median raw reading of one mount, in, NAN without enough good samples (auto_calib.hpp).
    double medianIn(int mount, int samples) {
        Sample s[3];
        sampleAll(s, samples);
        return s[mount].med;
    }

    // Robot parked square at a known distance from a wall. Prints raw medians.
    void printReadings() {
        Sample s[3];
        sampleAll(s, 8);
        for (int i = 0; i < 3; ++i)
            if (mounts[i].dev) std::printf("[dist] mount %d median %.2f in spread %.2f\n", i, s[i].med, s[i].spread);
    }

  private:
    struct Sample { double med, spread; };
    std::atomic<bool> busy_{false};
    bool contStarted_ = false;
    std::atomic<bool> contPaused_{false};

    static bool mountReady(const DistanceMount& m) {
        return m.dev && !std::isnan(m.rightIn) && !std::isnan(m.forwardIn) && !std::isnan(m.biasIn);
    }

    // Geometry for one mount at pose p. Returns false if the beam is not square
    // to a wall or the predicted beam is blocked. axis 0 = x, 1 = y. sign
    // converts (measured - predicted) into the pose correction.
    bool beamToWall(const arc::Pose& p, const DistanceMount& m, double maxSkew, double maxRange,
                    double& predRange, double& cosSkew, int& axis, double& sign, double& ux, double& uy) const {
        const double th = p.theta * M_PI / 180.0;
        const double sx = p.x + std::sin(th) * m.forwardIn + std::cos(th) * m.rightIn;
        const double sy = p.y + std::cos(th) * m.forwardIn - std::sin(th) * m.rightIn;
        double hs = std::fmod(p.theta + m.angleDeg, 360.0); if (hs < 0) hs += 360.0;
        const long q = std::lround(hs / 90.0);
        const double skewDeg = hs - 90.0 * q;
        if (std::fabs(skewDeg) > maxSkew) return false;
        cosSkew = std::cos(skewDeg * M_PI / 180.0);
        ux = std::sin(hs * M_PI / 180.0); uy = std::cos(hs * M_PI / 180.0);
        double predAlong;
        switch (static_cast<int>(q & 3)) {
            case 0: predAlong = field::kHalf - sy; axis = 1; sign = -1; break;   // +Y wall (red)
            case 1: predAlong = field::kHalf - sx; axis = 0; sign = -1; break;   // +X wall
            case 2: predAlong = sy + field::kHalf; axis = 1; sign = 1; break;    // -Y wall (blue)
            default: predAlong = sx + field::kHalf; axis = 0; sign = 1; break;   // -X wall
        }
        predRange = predAlong / cosSkew;
        if (predRange <= 0 || predRange > maxRange) return false;
        const double tc = std::tan(kConeHalfDeg * M_PI / 180.0);
        for (const auto& o : field::kObstacles) {
            const double t = (o.x - sx) * ux + (o.y - sy) * uy;
            if (t <= 0 || t >= predRange) continue;
            if (std::fabs((o.x - sx) * uy - (o.y - sy) * ux) < o.r + t * tc + 0.5) return false;
        }
        return true;
    }

    void runStopReset() {
        const uint32_t tw = pros::millis();
        while (pros::millis() - tw < static_cast<uint32_t>(kStillWaitMs)) {
            const arc::Pose v = arc::getSpeed(false);
            if (std::hypot(v.x, v.y) < kStillSpeedIn && std::fabs(v.theta) < kStillTurnDeg) break;
            pros::delay(10);
        }
        const arc::Pose p0 = chassis.getPose();
        if (!std::isfinite(p0.x) || !std::isfinite(p0.y) || !std::isfinite(p0.theta)) {
            if (verbose) std::printf("[reset] skipped, odometry pose is not finite\n");
            return;
        }
        Sample s[3];
        sampleAll(s, kSamples);
        const arc::Pose p1 = chassis.getPose();
        if (std::hypot(p1.x - p0.x, p1.y - p0.y) > kMoveTolIn || std::fabs(p1.theta - p0.theta) > kMoveTolDeg) {
            if (verbose) std::printf("[reset] skipped, robot moved while sampling\n");
            return;
        }
        // the readings span the sampling window, so compare them with its middle pose
        arc::Pose pm = p0;
        pm.x = 0.5f * (p0.x + p1.x); pm.y = 0.5f * (p0.y + p1.y);
        double c[2] = {0, 0}; int n[2] = {0, 0};
        for (int i = 0; i < 3; ++i) {
            const auto& m = mounts[i];
            if (!mountReady(m)) continue;
            double predRange, cs, sign, ux, uy; int axis;
            const char* why = "ok";
            if (!beamToWall(pm, m, kMaxSkewDeg, kMaxRangeIn + kRecoveryGateIn, predRange, cs, axis, sign, ux, uy)) why = "skip, no clear square wall in range";
            else if (std::isnan(s[i].med)) why = "skip, no valid reading";
            else if (s[i].spread > kMaxSpreadIn) why = "skip, readings noisy";
            else {
                const double d = s[i].med + m.biasIn;
                const double err = (d - predRange) * cs;
                const double gate = d < kTrustRangeIn ? kRecoveryGateIn : kGateIn;
                if (d > kMaxRangeIn) why = "skip, reading too long";
                else if (d < kMinRangeIn) why = "skip, reading too short to trust";
                else if (std::fabs(err) > gate) why = "REJECT, disagrees with odometry beyond the gate";
                else { c[axis] += sign * err; ++n[axis]; }
            }
            if (verbose) std::printf("[reset] mount %d read %.2f pred %.2f -> %s\n", i, s[i].med + m.biasIn, predRange, why);
        }
        if (!n[0] && !n[1]) return;
        const double dx = n[0] ? c[0] / n[0] : 0.0, dy = n[1] ? c[1] / n[1] : 0.0;
        arc::nudgePose(dx, dy);
        if (verbose) std::printf("[reset] applied dx %.2f dy %.2f\n", dx, dy);
    }

    void runContinuous() {
        double hist[3][3]; int fill[3] = {0, 0, 0}, head = 0;
        arc::Pose prev = chassis.getPose();
        while (true) {
            pros::delay(kContPeriodMs);
            const arc::Pose p = chassis.getPose();
            const double dt = kContPeriodMs / 1000.0;
            const double vx = (p.x - prev.x) / dt, vy = (p.y - prev.y) / dt;
            const double w = std::fabs(std::remainder(p.theta - prev.theta, 360.0)) / dt;
            prev = p;
            for (int i = 0; i < 3; ++i) {
                if (!mounts[i].dev) continue;
                const int mm = mounts[i].dev->get();
                hist[i][head] = (mm > 0 && mm < 9999) ? mm / 25.4 : NAN;
                fill[i] = std::min(3, fill[i] + 1);
            }
            head = (head + 1) % 3;
            if (contPaused_ || busy_ || w > kContMaxTurnRate) continue;
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) continue;
            double c[2] = {0, 0}; int n[2] = {0, 0};
            for (int i = 0; i < 3; ++i) {
                const auto& m = mounts[i];
                if (!mountReady(m) || fill[i] < 3) continue;
                double r[3] = {hist[i][0], hist[i][1], hist[i][2]};
                if (std::isnan(r[0]) || std::isnan(r[1]) || std::isnan(r[2])) continue;
                std::sort(r, r + 3);
                if (r[2] - r[0] > kMaxSpreadIn) continue;
                double predRange, cs, sign, ux, uy; int axis;
                if (!beamToWall(p, m, kContSkewDeg, kMaxRangeIn, predRange, cs, axis, sign, ux, uy)) continue;
                if (std::fabs(vx * ux + vy * uy) > kContMaxBeamSpeed) continue;   // sensor latency would lie
                if (r[1] + m.biasIn < kMinRangeIn) continue;
                const double err = (r[1] + m.biasIn - predRange) * cs;
                if (std::fabs(err) > kContGateIn) continue;
                c[axis] += sign * err; ++n[axis];
            }
            if (!n[0] && !n[1]) continue;
            auto step = [this](double v) { return std::clamp(v * kContAlpha, -kContMaxStepIn, kContMaxStepIn); };
            const double dx = n[0] ? step(c[0] / n[0]) : 0.0, dy = n[1] ? step(c[1] / n[1]) : 0.0;
            arc::nudgePose(dx, dy);   // not setPose(p + d): p is up to a tick old by now
        }
    }

    void sampleAll(Sample out[3], int samples) {
        double r[3][16]; int n[3] = {0, 0, 0};
        for (int k = 0; k < samples && k < 16; ++k) {
            for (int i = 0; i < 3; ++i) {
                if (!mounts[i].dev) continue;
                const int mm = mounts[i].dev->get();
                if (mm > 0 && mm < 9999) r[i][n[i]++] = mm / 25.4;
            }
            pros::delay(kSamplePeriodMs);
        }
        for (int i = 0; i < 3; ++i) {
            if (n[i] < 3) { out[i] = {NAN, NAN}; continue; }
            std::sort(r[i], r[i] + n[i]);
            const int c = n[i];
            out[i] = {(c % 2) ? r[i][c / 2] : 0.5 * (r[i][c / 2 - 1] + r[i][c / 2]), r[i][c - 1] - r[i][0]};
        }
    }
};


inline WallLocalizer localizer;

namespace skills {
// Out of time for the next piece. Back straight off the Goal to (bx, by), lower the
// lift, drive through (vx, vy) and stop on (px, py), which touches the Midfield.
// The points come from gen_route.py with the rest of the route.
inline void parkMidfield(float bx, float by, float vx, float vy, float px, float py) {
    std::printf("[t %5.2f] out of time, parking in the Midfield\n", elapsedMs() / 1000.0);
    chassis.moveToPoint(bx, by, {.timeout = 600, .forwards = false});
    dr4b::to(dr4b::kCarry);
    chassis.turnToPoint(vx, vy, {.timeout = 900});
    chassis.moveToPoint(vx, vy, {.timeout = 1500});
    chassis.turnToPoint(px, py, {.timeout = 700});
    chassis.moveToPoint(px, py, {.timeout = 2500});
    rclaw::hold();
}

// Drive forward until the robot origin is reachIn from (x, y), along the line from where
// the robot is NOW. Call it right after a turnToPoint at the same (x, y). The claw then
// lands on that point even when the robot started a little off the planned line. A move
// to a fixed stop point instead swings the claw about 0.8 in sideways for every inch the
// start was off (the first Loader grab missed that way in the simulator).
//
// Re-aim (route v21). moveToPoint steers at its stop point and stops steering 6 in from it. A robot
// that is 0.2 in to the side there ends up pointing 2 deg past the Goal, and the claw is 7 to 9 in
// ahead of the robot. Measured in the simulator: the robot believed it was aimed 1 to 3.6 deg off
// at most releases, which was most of the sideways miss on every Goal. So kReaimIn before the stop
// the drive is started again from where the robot is now. The new stop point lies on the line
// from the robot through (x, y), and the steering that follows turns the robot onto it.
// Costs no time. Only for a drive that is waited for (not async), and only when it starts at
// least 4 in further out (after a chained move or a long diagonal). 0 = off.
// Keep it at 16 or more. The steering needs about 10 in to settle before it switches off 6 in
// from the stop. Started later it is still turning at that moment and the robot swings 4 to 10 deg
// past (simulated at 12: a front rail hit the Goal base in 2 of 16 runs).
inline double kReaimIn = 18.0;
// roll: end still rolling (within 2 in, under 25 in/s) for a drive that carries straight on, like
// the one to the lift gate.
// Turn toward a point and drive to it, ending loosely because a turn follows. The route's branch without
// the red Midfield Pin S uses it (gen_route.py).
inline void hop(float x, float y, int turnMs, int moveMs) {
    chassis.turnToPoint(x, y, {.timeout = turnMs, .velocityExit = 60.0f, .errorExit = 3.0f, .settleTimeMs = 0});
    chassis.moveToPoint(x, y, {.timeout = moveMs, .velocityExit = 20.0f, .errorExit = 1.5f});
}
inline void reachTo(float x, float y, float reachIn, int timeoutMs, bool async = false, bool roll = false) {
    auto drive = [&](int timeout, bool as) {
        const arc::Pose p = chassis.getPose();
        const float d = std::hypot(x - p.x, y - p.y);
        const float k = d > reachIn ? (d - reachIn) / d : 0.0f;   // already inside reach: stay put
        arc::MoveToPointParams prm{.timeout = timeout, .async = as};
        if (roll) { prm.velocityExit = 25.0f; prm.errorExit = 2.0f; }
        chassis.moveToPoint(p.x + (x - p.x) * k, p.y + (y - p.y) * k, prm);
        return d - reachIn;
    };
    auto left = [&] { const arc::Pose p = chassis.getPose(); return std::hypot(x - p.x, y - p.y) - reachIn; };
    if (async || kReaimIn <= 0.0 || left() < kReaimIn + 4.0) { drive(timeoutMs, async); return; }
    const auto t0 = pros::millis();
    drive(timeoutMs, true);
    pros::delay(10);
    while (chassis.isInMotion() && left() > kReaimIn) pros::delay(10);
    if (!chassis.isInMotion()) return;   // timed out or cancelled before the re-aim point
    chassis.cancelMotion();
    chassis.waitUntilDone();             // the first drive has let go of the chassis
    drive(std::max(300, timeoutMs - static_cast<int>(pros::millis() - t0)), false);
}

// Aim fix, at the placing stop just before the release. If the robot believes it is pointing more
// than kAimTolDeg to the side of (x, y) it turns the last bit. The claw is 5 to 9 in ahead of the
// robot, so 3 deg is 0.3 to 0.5 in at the claw. Simulated: about 1 release in 6 on the Loader lanes
// arrives that far off, and those were the ones that missed the post. A missed post costs more
// than its own Pin, because the robot counts it as placed and every later release on that Goal
// is then too high. Does nothing (and takes no time) inside the tolerance.
inline double kAimTolDeg = 3.0;
inline int kAimTimeoutMs = 351;   // the simulator knows this turn by this number, keep it odd
// tolDeg: tighter for a release that others are stacked on. The first Pin on the Tall Goal uses 1.5:
// it came in 0.8 deg to one side on average (chained approach) and missed in 4 of 63 simulated runs,
// and the two units placed on it afterwards are lost with it.
inline void aimAt(float x, float y, double tolDeg = kAimTolDeg) {
    const arc::Pose p = chassis.getPose();
    const double off = std::remainder(std::atan2(x - p.x, y - p.y) * 180.0 / M_PI - p.theta, 360.0);
    if (!(std::fabs(off) > tolDeg) || std::hypot(x - p.x, y - p.y) < 3.0) return;
    std::printf("[t %5.2f] aim %.1f deg off, turning\n", elapsedMs() / 1000.0, off);
    chassis.turnToPoint(x, y, {.timeout = kAimTimeoutMs, .velocityExit = 10.0f, .errorExit = static_cast<float>(std::min(1.0, tolDeg / 2.0)), .settleTimeMs = 40});
}

// ---- Placing on a Goal, from what is REALLY on it ----
// The route used to release at heights and stops fixed in advance. After one failed grab every
// later release on that Goal was a whole object too high. Now the robot counts what it has put
// on each Goal and works out the lift height and the stop from that count when it gets there.
// It can only know about grabs the claw sensor did not confirm. An object that was released
// but missed the post still counts as placed.
inline int onGoal[4] = {0, 0, 0, 0}; // objects on the Short, Alliance and Tall Goal (dr4b::Goal order), then slot 3:
                                     // the second red Alliance Goal (48,24). A slot of -1 below means the Goal's own.
inline bool holding = true;          // false after a grab the claw sensor did not confirm. The preload starts in the claw
inline double kClawReachIn = 5.65;   // robot origin to the held object's centre, lift down. Was 6.5 with the 13.5 in arm, the shorter arm
                                     // brings the claw 0.85 in back. DERIVED from the CAD carriage (front face 3.42 in
                                     // ahead of the origin), the claw is not in the CAD. MEASURE. Same as S_LOAD_IN in gen_route.py
inline double kPlaceCarryIn = 0.4;   // how far past the claw centre a released object lands, the rollers throw it forward.
                                     // ASSUMED from the simulator. MEASURE: place 5 times, see how far past the post it lands
inline double kGoalMinIn = 5.80;     // closest the origin may come to a Goal centre: where the base seats in the aligner.
                                     // 5.80 = the aligner cut for the 12.5 in arm (aligner_round_v3). 15 Dec: the robot still has the
                                     // OLD aligner (6.70), Austin is cutting v3. With the old one every Pin lands 0.55 to 0.72 in
                                     // short (simulated mean 110 against 135). Set 6.70 here only to see that.
                                     // 25 Nov aligner (two round pieces): the base (r 3.22) rests on the two inner corners.
                                     // Drawn at 7.12, moved back 0.42 in: the tallest stacks need the Goal this close (4th on the
                                     // Tall Goal 6.70, 4th on the Short Goal 6.89) and missed at 7.12 (simulated). Was 5.0 with the
                                     // V plate (seat 4.72). MEASURE on the robot. Same as GOAL_MIN_IN in gen_route.py
inline double kEmptyStopIn = 14.0;   // with nothing in the claw, stop this far out so the low claw stays off the stack

inline void resetGoals() { onGoal[0] = onGoal[1] = onGoal[2] = onGoal[3] = 0; holding = true; }   // start of a run
// Call with the result of every rclaw::confirmGrip(). With no sensor value yet it assumes the grab worked.
inline void noteGrip(bool seen) {
    holding = seen || !rclaw::kSensorFitted || std::isnan(rclaw::kSeesObjectMm);
    if (!holding) std::printf("[t %5.2f] nothing in the claw, the next placement is skipped\n", elapsedMs() / 1000.0);
}
// units: 1 for a bare Pin, 2 for a Cup+Pin
inline double goalAngle(dr4b::Goal g, int units, int slot = -1) {
    return dr4b::levelAngle(g, onGoal[slot < 0 ? g : slot], units == 2 ? dr4b::kCupPin : dr4b::kPin);
}
inline void liftForGoal(dr4b::Goal g, int units, int slot = -1) {
    if (holding) dr4b::to(goalAngle(g, units, slot));
}
// ---- Seat and reset (29 Nov), OFF. One switch per Goal, in skills::onGoal order: Short (24,96), Alliance (24,48),
// Tall (72,72), second Alliance (48,24). With a switch on, every placement on that Goal drives in until the base is
// pressed into the aligner (kSeatPressIn past the seat), and goalReset() then writes the robot's position from the
// Goal: kGoalMinIn from its centre, on the line the robot faces. The heading is kept. It fixes both directions at once,
// which the one tracking wheel cannot do by itself.
// What it costs: the robot normally stops 0.4 to 0.5 in before the seat on low stacks, so seated their Pins drop that
// far past the post. Only right if the Goal does not move when pushed and kGoalMinIn is the MEASURED seat.
// Try it on one Goal first and watch the [goal reset] lines. The simulator cannot show the gain (its odometry is
// already within 0.16 in and its aligner does not centre the robot).
inline bool kSeatAndReset[4] = {false, false, false, false};
inline double kSeatPressIn = 0.2;       // aim this far past the seat so the base is really pressed in
inline double kGoalResetMaxIn = 1.5;    // a bigger jump than this is refused: the robot was not seated, or not at this Goal
// Call after the drive in, before the aim and the release. (gx, gy) is the Goal centre, field in.
inline void goalReset(float gx, float gy, dr4b::Goal g, int slot = -1) {
    if (!kSeatAndReset[slot < 0 ? g : slot] || !holding) return;
    const arc::Pose p = chassis.getPose();               // heading in deg, 0 = +y, clockwise
    const double th = p.theta * M_PI / 180.0;
    const double dx = gx - kGoalMinIn * std::sin(th) - p.x, dy = gy - kGoalMinIn * std::cos(th) - p.y;   // aligner on the FRONT: minus
    if (!std::isfinite(dx) || !std::isfinite(dy) || std::hypot(dx, dy) > kGoalResetMaxIn) {
        std::printf("[t %5.2f] [goal reset] REFUSED, would move the pose %.2f in\n", elapsedMs() / 1000.0, std::hypot(dx, dy));
        return;
    }
    arc::nudgePose(dx, dy);
    std::printf("[t %5.2f] [goal reset] pose moved dx %.2f dy %.2f\n", elapsedMs() / 1000.0, dx, dy);
}
// How far from the Goal centre the robot origin stops for this release
inline float goalStopIn(dr4b::Goal g, int units, int slot = -1) {
    const double a = goalAngle(g, units, slot);
    if (!holding || std::isnan(a)) return static_cast<float>(kEmptyStopIn);
    if (kSeatAndReset[slot < 0 ? g : slot]) return static_cast<float>(kGoalMinIn - kSeatPressIn);   // press the base into the aligner
    return static_cast<float>(std::max(kGoalMinIn, kClawReachIn + kPlaceCarryIn - dr4b::clawBackIn(a)));
}
inline void releaseOn(dr4b::Goal g, int units, int slot = -1) {
    if (!holding) return;
    const int s = slot < 0 ? g : slot;
    rclaw::release();
    onGoal[s] += units;
    holding = false;
    std::printf("[t %5.2f] Goal %d now holds %d\n", elapsedMs() / 1000.0, s, onGoal[s]);
}

// Rolling lift gate, 6 in short of the placing stop on a tall stack. Up to here the claw is still
// clear of the stack. With the lift up already the robot keeps rolling in. With the lift still more
// than kGateTolDeg low it brakes here and waits, as the route did every time before (0.5 s each).
inline double kGateTolDeg = 1.5;   // 1.5 deg is 0.63 in of height near the bottom, inside kDropClearIn
inline void liftGate(int timeoutMs) {
    const double t = dr4b::target();
    if (!holding || std::isnan(t) || dr4b::angle() > t - kGateTolDeg) return;
    leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_BRAKE);
    leftDrive.brake();
    rightDrive.brake();
    std::printf("[t %5.2f] lift gate, waiting for the lift at %.1f of %.1f deg\n", elapsedMs() / 1000.0, dr4b::angle(), t);
    dr4b::waitSettled(timeoutMs);
    leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}

// Toggle visit, with the robot facing the wall and the front rails a few inches off it.
// Fixes the pose off the wall, closes to gapIn with the drive held (the paddle would push
// a coasting robot back out of reach), then spins the paddle. Skipped when the lift is
// not up at kToggleUp, because the held Pin would be pressed on the wall.
inline double kToggleLowDeg = 3.0;   // the Toggle visit goes ahead with the lift up to this far under kToggleUp
inline void toggleVisit(double frontIn, double gapIn) {
    // 16 Dec: this wanted the lift SETTLED at kToggleUp. On the robot the lift stopped 1.4 to 1.9 deg short of
    // its target and never counted as settled, which would have skipped every Toggle visit (30 points in a
    // match). What matters is that the claw and Pin are above the wall: next to a wall the lift has to be
    // above 35 deg, so up to kToggleLowDeg under kToggleUp (40) still goes ahead.
    const bool aimed = !std::isnan(dr4b::kToggleUp) && dr4b::target().load() == dr4b::kToggleUp;
    if (aimed) dr4b::waitSettled(400);
    if (!aimed || !(dr4b::angle() >= dr4b::kToggleUp - kToggleLowDeg)) {
        std::printf("[toggle] SKIPPED, the lift is at %.1f deg, not up at kToggleUp\n", dr4b::angle());
        return;
    }
    localizer.resetNow();
    pros::delay(20);
    for (int i = 0; i < 28 && localizer.busy(); ++i) pros::delay(10);   // was a fixed 300 ms, the fix takes 130 to 270
    leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    localizer.closeToWall(frontIn, gapIn);
    toggle::flip();
    leftDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
    rightDrive.set_brake_mode_all(pros::E_MOTOR_BRAKE_COAST);
}
}  // namespace skills

// Every unset value switches a feature off without an error (a NAN lift target is
// skipped, a NAN bias means no wall fix, ...). Lists them all. Returns how many.
inline int preflight() {
    int n = 0;
    auto need = [&n](bool missing, const char* what) {
        if (missing) { std::printf("[preflight] MISSING %s\n", what); ++n; }
    };
    auto anyNan = [](const double* v, int count) {
        for (int i = 0; i < count; ++i) if (std::isnan(v[i])) return true;
        return false;
    };
    need(std::isnan(dr4b::kP) || std::isnan(dr4b::kD) || std::isnan(dr4b::kG), "dr4b kP kD kG, the lift never moves in auton");
    need(std::isnan(dr4b::kTolDeg), "dr4b::kTolDeg, every lift wait is skipped and releases happen at any height");
    need(std::isnan(dr4b::kCarry) || std::isnan(dr4b::kToggleUp), "dr4b kCarry / kToggleUp");
    need(anyNan(dr4b::kShort, 4), "dr4b::kShort[0..3] (stacking model)");
    need(anyNan(dr4b::kAlliance, 5), "dr4b::kAlliance[0..4] (stacking model)");
    need(anyNan(dr4b::kTall, 3), "dr4b::kTall[0..2] (Tall Goal seat and base height)");
    need(rclaw::kSensorFitted && std::isnan(rclaw::kSeesObjectMm), "rclaw::kSeesObjectMm, every grip waits its full timeout and floor creeps never stop early");
    if (!rclaw::kSensorFitted) std::printf("[preflight] no claw sensor fitted: grabs run on their timers\n");
    const char* mount[3] = {"front distance biasIn, no wall fixes from it", "left distance biasIn, no wall fixes from it",
                            "right distance biasIn, no wall fixes from it"};
    for (int i = 0; i < 3; ++i) need(std::isnan(localizer.mounts[i].biasIn), mount[i]);
    need(std::isnan(localizer.kBackBumperIn), "kBackBumperIn, the back square fixes heading only");
    std::printf("[preflight] %d missing\n", n);
    return n;
}

// The ATTICUS-generated skills routine (src/skills_dr4b.cpp).
void skillsDr4b();
