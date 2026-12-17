#include "main.h"
#include "autons.hpp"
#include "drive_mix.hpp"
#include "dual_imu.hpp"
#include "GenSelector/selector.hpp"
#include "gen/electronics.h"
#include "gen/features.hpp"
#include "gen/setup.hpp"
#include "skills_support.hpp"
#include "auto_calib.hpp"
#include "pros/apix.h"

// 17 Dec, at the competition: plugged into field control the program sends NOTHING to the terminal. All the
// [levels], [preflight], [square], [reset] and route lines otherwise go out over the radio next to the driver's
// sticks. Called at every entry point, because the field cable can go in before or after the program starts.
// Off the field (pits, practice with the cable in the controller) the terminal works as before.
void quietOnField() {
    static bool done = false;
    if (done || !pros::competition::is_connected()) return;
    done = true;
    pros::c::serctl(SERCTL_DEACTIVATE, reinterpret_cast<void*>(0x74756f73));   // "sout"
    pros::c::serctl(SERCTL_DEACTIVATE, reinterpret_cast<void*>(0x72726573));   // "serr"
}


using DriveMode = arc::Controller::DriveMode;
using Button = arc::Controller::Button;

// ========================= User Template =========================
// Edit this section first when reusing the project on a new robot.
// 1) Update motor/sensor ports.
// 2) Update drivetrain geometry and wheel RPM.
// 3) Update PID constants after tuning.

// auton 7.87 inches center of bot

arc::Controller controller(arc::Controller::DriveMode::Arcade2Stick, 3, 10.0, false);

arc::MotorGroup leftDrive({-4, 2}, 600.0, 1.33);
arc::MotorGroup rightDrive({11, -12}, 600.0, 1.33);

// pros::Rotation horizontalEncoder(-15);
pros::Rotation verticalEncoder(13);   // was -13: it counted backwards (16 Dec, driving forward 3 ft read y -36.7)

arc::MotorGroup liftMotors({7, -17}, 100.0, 1.0);
arc::MotorGroup clawRollers({-15}, 200.0, 1.0);
arc::MotorGroup toggleMotors({-8, 14}, 200.0, 1.0);   // two 5.5W motors, 14 spins opposite to 8 (both flipped 16 Dec)
int kClawOpenMs = 400;   // STARTING VALUE. How long the claw rollers run when Y goes down (TUNE until the claw is just open)
pros::Rotation liftRotation(1);
pros::Distance clawSensor(3);
pros::Distance frontDist(6);
pros::Distance leftDist(9);
pros::Distance rightDist(19);

// Final CAD: both flat under the cross member, 2.0 in behind the traction axle (the robot origin)
constexpr double kImuARightIn = -2.59, kImuAForwardIn = -2.00;
constexpr double kImuBRightIn = 2.09, kImuBForwardIn = -2.00;
// Scales MEASURED on the robot, 16 Dec (self calibration, 5 runs: A 1.0101 to 1.0111, B 1.0087 to 1.0092).
// A saved calibration on the microSD card replaces them. They were 1.0, 1.0.
arc::DualIMU imu(10, 20, {.scale = {1.0100, 1.0085}});


// Offset MEASURED 16 Dec: -0.10 to -0.41 over 5 spins, mean -0.2 (noisy, but every one negative). CAD said +0.364.
arc::TrackingWheel verticalTrackingWheel(&verticalEncoder, 2.0, -0.20);
// arc::TrackingWheel horizontalTrackingWheel(&horizontalEncoder, 2.0, -2.469176);


constexpr arc::Motion::DrivetrainProfile drivetrainProfile{
    .trackWidthIn = 10.63f,
    .wheelDiameterIn = 2.75f,  // 6 wheels, 2.75 in: omni, traction (middle), omni per side
    .wheelRpm = 450.0f,
    .horizontalDrift = 8.0f,   // 8 = centre traction wheels hold the robot sideways (2 is for all omni)
};

// STARTING VALUES from the simulator (17 Nov), not tuned on the robot. Swept on 9 modelled
// robots (6.1 kg +-10 %, 3x range of drive friction). Useful ranges: kP 14 to 18, kI 30 to 60,
// kD 0.8 to 1.2. Stops short or creeps at the end: raise kI, then kP. Overshoots or shakes
// at the end: raise kD, then lower kP. moveToPoint always reads the kP curve at 12, so with
// scale 12 only the average of initial and final matters. Keep them equal.
// Before: kP 5.73, kI 0.88, kD 0.01, integralRange 6.
constexpr arc::Motion::ControllerProfile lateralProfile{
    .gains = {
        .proportional = {.initial = 16.0f, .final = 16.0f, .scale = 12.0f, .power = 1.0f},
        .kI = 40.0f,
        .kD = 0.9f,
        .integralRange = 2.5f,
        .integralSignReset = true,
    },
    .exits = {
        .timeout = 2200,
        .velocityExit = 6.0f,
        .errorExit = 0.6f,
        .halfPlaneExit = true,
        .halfPlaneTolerance = 2.4f,
    },
};

// STARTING VALUES from the simulator (17 Nov), not tuned on the robot. Swept on 9 modelled
// robots (8x range of turning scrub, +-30 % yaw inertia). initial is the gain near the target,
// final the gain far from it. Useful ranges: initial 8 to 12, final 3 to 4, kI 30 to 60,
// kD 0.35 to 0.6. Stops a degree or two short: raise kI. Overshoots: raise kD or lower final.
// Buzzes when stopped: lower initial. Keep derivativeAlpha at 0.5 or more, 0.15 made these
// gains overshoot badly in the simulator.
// Before: initial 2.6, final 4.6, kI 0, kD 0.157, integralRange 5, derivativeAlpha 0.15.
constexpr arc::Motion::ControllerProfile angularProfile{
    .gains = {
        .proportional = {.initial = 10.0f, .final = 3.5f, .scale = 28.0f, .power = 1.5f},
        .scheduleMode = arc::GainScheduleMode::FilteredCurrentError,
        .scheduleAlpha = 0.15f,
        .derivativeAlpha = 1.0f,
        .kI = 60.0f,
        .kD = 0.45f,
        .integralRange = 8.0f,
        .integralSignReset = true,
    },
    .correctionGains = {
        .proportional = {.initial = 0.0f, .final = 0.0f, .scale = 1.0f, .power = 1.0f},
        .kD = 0.0f,
    },
    .exits = {
        .timeout = 2400,
        .velocityExit = 3.0f,
        .errorExit = 4.0f,
        .halfPlaneExit = false,
        .settleTimeMs = 150,
    },
};

constexpr arc::Motion::OdomProfile odomProfile{
    .vertical1 = &verticalTrackingWheel,
    .vertical2 = nullptr,
    .horizontal1 = nullptr,
    .horizontal2 = nullptr,
    .imu = &imu,
};
// ======================= End User Template =======================

arc::Drivetrain drivetrain = drivetrainProfile.toGen(&leftDrive, &rightDrive);
arc::ControllerSettings lateralController = lateralProfile.toGen();
arc::ControllerSettings angularController = angularProfile.toGen();
arc::OdomSensors odomSensor = odomProfile.toGen();
arc::Chassis chassis(drivetrain, lateralController, angularController, odomSensor);

double selectorX() { return chassis.getPose().x; }
double selectorY() { return chassis.getPose().y; }
double selectorTheta() { return chassis.getPose().theta; }
double selectorImuA() { return imu.rawRotation(0); }
double selectorImuB() { return imu.rawRotation(1); }


namespace Auton {

void boomerangTest();
void pidTest();
void doNothing() {}

}


// The first row is what runs when nobody touches the screen: nothing, so a forgotten pick in a
// match cannot drive the skills route across the Autonomous Line. PICK Skills before a skills run.
robot::AutonRoutineList autonRoutines = {
    {"Do Nothing", static_cast<robot::AutonFunc>(Auton::doNothing)},
    {"Skills", static_cast<robot::AutonFunc>(skillsDr4b)},
    // SAFE = one Pin (the preload) and the Toggle, no Cup pickup
    {"Red 1 SAFE", static_cast<robot::AutonFunc>(Auton::matchRed1Safe)},
    {"Red 2 SAFE", static_cast<robot::AutonFunc>(Auton::matchRed2Safe)},
    {"Blue 1 SAFE", static_cast<robot::AutonFunc>(Auton::matchBlue1Safe)},
    {"Blue 2 SAFE", static_cast<robot::AutonFunc>(Auton::matchBlue2Safe)},
    {"Red 1 (red wall)", static_cast<robot::AutonFunc>(Auton::matchRed1)},
    {"Red 2 (audience wall)", static_cast<robot::AutonFunc>(Auton::matchRed2)},
    {"Blue 1 (blue wall)", static_cast<robot::AutonFunc>(Auton::matchBlue1)},
    {"Blue 2 (far wall)", static_cast<robot::AutonFunc>(Auton::matchBlue2)},
    // The two grey Short Goal corners: Toggle ONLY, the preload stays in the claw. Named wall first, then the wall beside it
    {"BlueW by audience", static_cast<robot::AutonFunc>(Auton::matchCornerBlueWall)},
    {"AudW by blue", static_cast<robot::AutonFunc>(Auton::matchCornerAudienceWall)},
    {"RedW by far", static_cast<robot::AutonFunc>(Auton::matchCornerRedWall)},
    {"FarW by red", static_cast<robot::AutonFunc>(Auton::matchCornerFarWall)},
    {"Red 1 + wall stack", static_cast<robot::AutonFunc>(Auton::matchRed1Wall)},
    {"Red 2 + wall stack", static_cast<robot::AutonFunc>(Auton::matchRed2Wall)},
    {"Blue 1 + wall stack", static_cast<robot::AutonFunc>(Auton::matchBlue1Wall)},
    {"Blue 2 + wall stack", static_cast<robot::AutonFunc>(Auton::matchBlue2Wall)},
    {"Red 1 wall only", static_cast<robot::AutonFunc>(Auton::matchRed1WallOnly)},
    {"Red 2 wall only", static_cast<robot::AutonFunc>(Auton::matchRed2WallOnly)},
    {"Blue 1 wall only", static_cast<robot::AutonFunc>(Auton::matchBlue1WallOnly)},
    {"Blue 2 wall only", static_cast<robot::AutonFunc>(Auton::matchBlue2WallOnly)},
#if ARC_RAMSETE_LQR_ENABLED
    {"RAMSETE-LQR Test", static_cast<robot::AutonFunc>(Auton::ramseteLqrTestRoutine)},
    {"RAMSETE-LQR Tau Step", static_cast<robot::AutonFunc>(Auton::ramseteLqrTauTest)},
#endif
};

const robot::SelectorConfig autonSelectorConfig{
    .input = {
        .type = robot::SelectorInputType::BrainScreen,
    },
    .menu = {
        .teamNumber = "14683A",
    },
    .devices = robot::SelectorDevicesConfig(
        {"Left Drive", &leftDrive, 0},
        {"Right Drive", &rightDrive, 0},
        {"Lift", &dr4b::motors(), 0}
    ),
    .terminal = {
        .fields = {
            {"X", selectorX, 2},
            {"Y", selectorY, 2},
            {"Theta", selectorTheta, 2},
            {"IMU A raw", selectorImuA, 1},
            {"IMU B raw", selectorImuB, 1},
        },
        .refreshMs = 50,
    },
    .lcdLine = 4,
    .pollDelayMs = 20,
};

robot::AutonSelector autonSelector(autonSelectorConfig, autonRoutines);

void initialize() {
    // Startup takes about 3 s while the two IMUs calibrate. The controller says so, and afterwards
    // shows how long each part took: I = IMUs, T = everything.
    quietOnField();
    const std::uint32_t initStart = pros::millis();
    controller.raw().print(0, 0, "Starting, keep still");
    chassis.calibrate();
    const std::uint32_t imuMs = pros::millis() - initStart;
    chassis.setPose(0, 0, 0);
    dr4b::zeroAtRest();  // lift must be resting on its bottom stop at power-on
    dr4b::computeRouteTargets();   // fills the Goal angles from the stacking model
    calib::load();   // IMU scales and distance sensor offsets the robot measured itself (auto_calib.hpp)
    if (rclaw::kSensorFitted) rclaw::sensor();  // wake the claw sensor now, autonomous() reads the preload through it straight away
#ifndef COLLECT_MODE
    autonSelector.start();   // auton list on the Brain screen
#endif
    if (preflight() > 0) controller.raw().rumble("---");  // long buzz = auton is missing tuned values, read the terminal
    pros::delay(60);
    controller.raw().print(2, 0, "I %.1fs T %.1fs %s", imuMs / 1000.0, (pros::millis() - initStart) / 1000.0,
                           imu.get_status() == pros::ImuStatus::error ? "NO IMU" : "ok");
    pros::delay(60);
}

namespace {

void pidTestPause() { pros::delay(500); }

}

// Disabled on the field: the picked auton stays on the controller screen, so the pick can be
// checked from the driver station before the match starts.
extern const robot::AutonFunc kRunThisAuton;   // set further down: when it is, the Brain screen pick is not what runs
void showSelectionWhileDisabled() {
    std::size_t shown = static_cast<std::size_t>(-1);
    while (true) {
        quietOnField();
        const std::size_t index = autonSelector.selectedIndex();
        if (index != shown) {
            if (kRunThisAuton) controller.raw().print(0, 0, "%-19.19s", "Auton FIXED in code");
            else controller.raw().print(0, 0, "%-19.19s", index < autonRoutines.size() ? autonRoutines[index].first.c_str() : "?");
            shown = index;
        }
        pros::delay(100);
    }
}

void disabled() { showSelectionWhileDisabled(); }

void competition_initialize() { showSelectionWhileDisabled(); }

void Auton::boomerangTest() {
    // chassis.moveToPose(24, 24, 90, {.timeout = 2000, .velocityExit = -1, .errorExit = -1, .halfPlaneExit = false, .halfPlaneTolerance = 2});
    // chassis.moveToPoint(0, 24);
    // chassis.moveToPoint(0, 0);
    // chassis.moveToPoint(24, 24);
    // chassis.moveToPoint(0, 0);

    // chassis.moveToPoint(24, 24, {.timeout = 2000, .velocityExit = 6, .errorExit = 0.0, .forwards = true, .maxSpeed = 100, .halfPlaneExit = true, .halfPlaneTolerance = 2.4f});
    // chassis.moveToPoint(0, 24, {.timeout = 2000, .velocityExit = 6, .errorExit = 0.0, .forwards = true, .maxSpeed = 100, .halfPlaneExit = true, .halfPlaneTolerance = 2.4f});
    // chassis.moveToPoint(24, 24, {.timeout = 2000, .velocityExit = 6, .errorExit = 0.0, .forwards = true, .maxSpeed = 100, .halfPlaneExit = true, .halfPlaneTolerance = 2.4f});
    // chassis.moveToPoint(0, 0, {.timeout = 2000, .velocityExit = 0, .errorExit = 0.0, .forwards = false, .maxSpeed = 100, .halfPlaneExit = true, .halfPlaneTolerance = 2.4f});

    // chassis.moveToPoint(24, 24, {
    //     .timeout = 2000,
    //     .velocityExit = -1,
    //     .errorExit = -1,
    //     .forwards = true,
    //     .maxSpeed = 100,
    //     .minSpeed = 30,
    //     .halfPlaneExit = true,
    //     .halfPlaneTolerance = 2.4f,
    //     .settle = false,
    // });

    // chassis.moveToPoint(0, 24, {
    //     .timeout = 2000,
    //     .velocityExit = -1,
    //     .errorExit = -1,
    //     .forwards = true,
    //     .maxSpeed = 100,
    //     .minSpeed = 30,
    //     .halfPlaneExit = true,
    //     .halfPlaneTolerance = 2.4f,
    //     .settle = false,
    // });

    // chassis.moveToPoint(24, 24, {
    //     .timeout = 2000,
    //     .velocityExit = -1,
    //     .errorExit = -1,
    //     .forwards = true,
    //     .maxSpeed = 100,
    //     .minSpeed = 30,
    //     .halfPlaneExit = true,
    //     .halfPlaneTolerance = 2.4f,
    //     .settle = false,
    // });

    // chassis.moveToPoint(0, 0, {
    //     .timeout = 2500,
    //     .velocityExit = 6.0f,
    //     .errorExit = 0.6f,
    //     .forwards = false,
    //     .maxSpeed = 100,
    //     .minSpeed = 0,
    //     .halfPlaneExit = false,
    //     .settle = true,
    // });




    // chassis.moveToPose(24, 24, 45, {
    //     .timeout = 2000,
    //     .velocityExit = -1,
    //     .errorExit = -1,
    //     .forwards = true,
    //     .maxSpeed = 100,
    //     .minSpeed = 30,
    //     .halfPlaneExit = true,
    //     .halfPlaneTolerance = 2.4f,
    //     .settle = false,
    // });

    // chassis.moveToPose(0, 24, 270, {
    //     .timeout = 2000,
    //     .velocityExit = -1,
    //     .errorExit = -1,
    //     .forwards = true,
    //     .maxSpeed = 100,
    //     .minSpeed = 30,
    //     .halfPlaneExit = true,
    //     .halfPlaneTolerance = 2.4f,
    //     .settle = false,
    // });

    // chassis.moveToPose(24, 24, 90, {
    //     .timeout = 2000,
    //     .velocityExit = -1,
    //     .errorExit = -1,
    //     .forwards = true,
    //     .maxSpeed = 100,
    //     .minSpeed = 30,
    //     .halfPlaneExit = true,
    //     .halfPlaneTolerance = 2.4f,
    //     .settle = false,
    // });

    // // Drive backward southwest while the robot's front faces northeast.
    // chassis.moveToPose(0, 0, 0, {
    //     .timeout = 2500,
    //     .velocityExit = 6.0f,
    //     .errorExit = 0.6f,
    //     .forwards = false,
    //     .maxSpeed = 100,
    //     .minSpeed = 0,
    //     .halfPlaneExit = false,
    //     .settle = true,
    // });


    // Assumes the robot starts at (0, 0, 0).

    // Assumes the robot starts at (0, 0, 0).

    chassis.moveToPose(24, 24, 45, {
        .timeout = 2000,
        .velocityExit = -1,
        .errorExit = -1,
        .forwards = true,
        .dLead = 8.0f,
        .gLead = 0.35f,
        .maxSpeed = 100,
        .minSpeed = 30,
        .halfPlaneExit = true,
        .halfPlaneTolerance = 2.4f,
        .settle = false,
    });

    chassis.moveToPose(0, 24, 245, {
        .timeout = 2000,
        .velocityExit = -1,
        .errorExit = -1,
        .forwards = true,
        .dLead = 8.0f,
        .gLead = 0.35f,
        .maxSpeed = 100,
        .minSpeed = 30,
        .halfPlaneExit = true,
        .halfPlaneTolerance = 2.4f,
        .settle = false,
    });

    chassis.moveToPose(0, 0, 180, {
        .timeout = 2500,
        .velocityExit = 6.0f,
        .errorExit = 0.6f,
        .forwards = true,
        .dLead = 3.0f,
        .gLead = 0.0f,
        .maxSpeed = 100,
        .minSpeed = 0,
        .halfPlaneExit = false,
        .settle = true,
    });

    //  chassis.turnToHeading(0, {.timeout = 1500, .velocityExit = 3, .errorExit = 4, .lockedSide = arc::LockedSide::RIGHT});

}


void Auton::pidTest() {
    chassis.setPose(0, 0, 0);
    for (float heading : {10.0f, 20.0f, 30.0f, 45.0f, 60.0f, 75.0f, 90.0f, 120.0f, 135.0f, 150.0f, 180.0f}) {
        chassis.turnToHeading(heading);
        pidTestPause();
        chassis.turnToHeading(0);
        pidTestPause();
    }

    chassis.setPose(0, 0, 0);
    for (float distance : {6.0f, 12.0f, 24.0f, 36.0f, 48.0f}) {
        chassis.moveDistance(distance);
        pidTestPause();
        chassis.moveDistance(-distance);
        pidTestPause();
    }
}

// 17 Dec: THE auton that runs, whatever the Brain screen shows. Start with the back on the wall, preload Pin onto the
// Alliance Goal, back off, Toggle, off the wall. Pick the start the robot is on:
//   Auton::matchRed1Safe (red wall)   Auton::matchRed2Safe (audience wall)   Auton::matchBlue1Safe (blue wall)   Auton::matchBlue2Safe (far wall)
// nullptr = the Brain screen pick decides again.
// Austin, 17 Dec, next match: BLUE alliance, back on the BLUE wall, at the blue Alliance Goal. SAFE: the preload onto
// that Goal, then the blue wall Toggle. It is the Red 2 SAFE routine that ran on the field, turned to this wall.
// Before this: Auton::matchCornerAudienceWall (blue, audience wall corner, never run), Auton::matchRed2Safe (red, audience wall).
const robot::AutonFunc kRunThisAuton = Auton::matchBlue1Safe;

// 17 Dec (Austin): when the whole routine is done the claw opens all the way. That finds its open stop, so the
// driver's first close is the right number of degrees. Left alone when the robot still holds something (the grey
// corner routes keep the preload), because opening would drop it.
void clawOpenAfterAuton() {
    if (skills::holding) { std::printf("[claw] still holding an object, not opened after the auton\n"); return; }
    rclaw::openFully();
}

void autonomous() {
    quietOnField();
    calib::clawFromPreload();   // claw sensor value from the preload, when the code has none
#ifndef SIM_REPO_DIR   // the simulator keeps picking its routine with SIM_AUTON
    if (kRunThisAuton) { kRunThisAuton(); clawOpenAfterAuton(); return; }
#endif
    autonSelector.runSelected(Auton::doNothing);   // picked on the Brain screen: skills or one of the four match starts
    clawOpenAfterAuton();
}

#ifdef COLLECT_MODE
#include "collect.hpp"   // slot 2 data collection program, see the top of that file
#endif

void opcontrol() {
#ifdef COLLECT_MODE
    collect::run();
#endif
    quietOnField();
    controller.raw().rumble(".");
    rclaw::motorDeg();   // start the claw motor counter at 0
    chassis.cancelAllMotions();  // an auton move cut off mid-run would otherwise keep fighting the sticks
    // An auton cut off during the Toggle visit leaves the drive on HOLD (toggleVisit) or BRAKE (closeToWall)
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    dr4b::target() = NAN;  // driver owns the lift, stops the auton hold loop writing to it
    dr4b::motors().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);  // lift stays put when R1/R2 are released
    // Lift stages. Up / Down pick the stage (shown on the controller), R2 sends the lift
    // to it, R1 brings it back down to the pickup height. X / B still move it by hand.
    const auto& stages = dr4b::driverStages();
    const int lastStage = static_cast<int>(stages.size()) - 1;
    int stage = 0, shownStage = -1;
    bool goingDown = false;
    std::uint32_t lastPrint = 0;
    while (true) {
        if (controller.pressed(Button::Up)) stage = std::min(stage + 1, lastStage);
        if (controller.pressed(Button::Down)) stage = std::max(stage - 1, 0);
        if (controller.pressed(Button::R2) && lastStage >= 0) {
            dr4b::to(stages[stage]);
            goingDown = false;
        }
        if (controller.pressed(Button::R1)) {
            dr4b::to(dr4b::kLoader);
            goingDown = true;
        }
        // Down and resting on the stop: let go, so the motors do not push into it all match
        if (goingDown && dr4b::angle() < dr4b::kLoader + 1.5) {
            dr4b::target() = NAN;
            goingDown = false;
        }
        // Manual, both towers together. X up, B down, full power with no soft stops: the driver
         // can run it all the way to either hard stop. Touching either one takes the lift back from the macro.
        const int liftCmd = controller.holding(Button::X) ? 127 : controller.holding(Button::B) ? -127 : 0;
        if (liftCmd != 0) {
            dr4b::target() = NAN;
            goingDown = false;
        }
        if (std::isnan(dr4b::target())) {   // nobody is driving the lift to a target
            if (liftCmd == 0) dr4b::motors().brake();
            else dr4b::motors().move(liftCmd);
        }
        // The controller screen takes one line at a time, at most every 50 ms
        if (stage != shownStage && pros::millis() - lastPrint > 60) {
            controller.raw().print(0, 0, "Lift stage %d of %d   ", stage + 1, lastStage + 1);
            shownStage = stage;
            lastPrint = pros::millis();
        }
        // Lift readout for tuning the stages: lift angle (deg) and raw motor degrees, line 2
        static std::uint32_t lastLiftPrint = 0;
        // not on the field: it is a tuning readout, and 4 screen updates a second ride on the same radio as the sticks
        if (!pros::competition::is_connected() && pros::millis() - lastLiftPrint > 250 && pros::millis() - lastPrint > 60) {
controller.raw().print(1, 0, "M%4.0f A%3.0f C%6.0f ", lift_ctrl::meanFinite(dr4b::motors().get_position_all()),
                                   dr4b::angle(), rclaw::motorDeg());   // C = claw motor degrees since the program started
            lastLiftPrint = lastPrint = pros::millis();
        }

        // Self calibration: hold LEFT and RIGHT for half a second, back bumper on a clear wall.
        // Never under field control, the robot drives itself for about 12 s (auto_calib.hpp).
        static std::uint32_t calHeldSince = 0;
        const bool calKeys = controller.raw().get_digital(pros::E_CONTROLLER_DIGITAL_LEFT) &&
                             controller.raw().get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT);
        // 16 Dec: OFF in this program for the competition, so two buttons held by accident in the pits cannot
        // send the robot driving by itself. The Collect program (slot 2) still runs it, hold A there.
        const bool selfCalHere = false;
        if (!selfCalHere || !calib::kSelfCalEnabled || !calKeys || pros::competition::is_connected()) calHeldSince = 0;
        else if (calHeldSince == 0) calHeldSince = pros::millis();
        else if (pros::millis() - calHeldSince > 500) {
            calHeldSince = 0;
            controller.raw().print(0, 0, "Calibrating...      ");
            const bool ok = calib::run();
            pros::delay(60);
            controller.raw().print(0, 0, ok ? "Calibration saved   " : "Calibration FAILED  ");
            shownStage = -1;
            lastPrint = pros::millis() + 2000;
            continue;
        }

        // Roller claw. L1 pulls in until the claw sensor sees the object, then holds. L2 pushes out.
        // Y: as it goes down the rollers run (the L1 way) for kClawOpenMs so the claw opens (the closed claw hits the wall before
        // the paddle reaches the Toggle). Y held also spins the Toggle motors, below
        static uint32_t clawOpenUntil = 0;
        if (controller.pressed(Button::Y)) clawOpenUntil = pros::millis() + kClawOpenMs;
        // Pinch claw: L1 opens (until its open stop), L2 closes (98 motor deg from open, no further)
        if (controller.holding(Button::L1) || pros::millis() < clawOpenUntil) rclaw::driveOpen();
        else if (controller.holding(Button::L2)) rclaw::driveClose();
        else rclaw::idle();

        // Toggle: both motors full power for as long as Y is held
        if (controller.holding(Button::Y)) toggleMotors.move(127);
        else toggleMotors.brake();

        const auto [leftOutput, rightOutput] = drive_mix::mix(
            controller.raw().get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
            controller.raw().get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        static int leftNow = 0, rightNow = 0;   // what the drive is getting, ramped toward the sticks (drive_mix::slew)
        leftNow = drive_mix::slew(leftNow, leftOutput);
        rightNow = drive_mix::slew(rightNow, rightOutput);
        chassis.tank(leftNow, rightNow);

        pros::delay(10);
    }
}
