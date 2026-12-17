#pragma once
// DATA COLLECTION program (slot 2). Built only with -DCOLLECT_MODE, included from main.cpp
// right above opcontrol(), so it uses main.cpp's own devices. The match program never has it.
//
// It runs untethered. Everything it collects is
//   shown on the Brain screen,
//   saved on the microSD card (calibration: /usd/override_cal.txt, which the match program loads
//   by itself. Lift points: /usd/collect_lift.txt),
//   and printed to the terminal every 2 s, so plugging the USB cable back in while it is still
//   running hands the whole lot over.
//
// Controls
//   sticks        drive, as in the match program
//   X / B         lift up / down, full power, no stops
//   L1 / L2       claw in / out
//   A, held 1 s   self calibration (auto_calib.hpp): back on a clear wall, lift down. About 15 s
//   Y             save a lift point: the lift's motor degrees right now
//   LEFT          delete the last lift point
//   RIGHT, 1 s    delete all lift points
//   R2 / R1       go to the lift point picked with UP / DOWN / back down (to check a saved point)

#include <cstdio>
#include <vector>

#include "liblvgl/lvgl.h"

namespace collect {
inline const char* kLiftFile = "/usd/collect_lift.txt";

inline std::vector<double> points;   // lift motor degrees, in the order they were saved
inline int calState = 0;             // 0 not run, 1 ok and saved, 2 ran but out of range / not saved
inline bool sdOk = false;

inline double liftMotorDeg() { return lift_ctrl::meanFinite(dr4b::motors().get_position_all()); }
inline double inchesOf(pros::Distance& d) {
    const int mm = d.get();
    return mm > 0 && mm < 9000 ? mm / 25.4 : NAN;
}

inline void loadPoints() {
    std::FILE* f = std::fopen(kLiftFile, "r");
    if (!f) return;
    double v;
    while (points.size() < 16 && std::fscanf(f, "%lf", &v) == 1) points.push_back(v);
    std::fclose(f);
}
inline void savePoints() {
    std::FILE* f = std::fopen(kLiftFile, "w");
    sdOk = f != nullptr;
    if (!f) return;
    for (double p : points) std::fprintf(f, "%.1f\n", p);
    std::fclose(f);
}

inline std::string pointList() {
    std::string s;
    char b[24];
    for (std::size_t i = 0; i < points.size(); ++i) {
        std::snprintf(b, sizeof b, "%s%d:%.0f", i ? "  " : "", static_cast<int>(i + 1), points[i]);
        s += b;
        if (i % 6 == 5) s += "\n";
    }
    return s.empty() ? "none yet" : s;
}

inline void dump() {
    const arc::Pose p = chassis.getPose();
    std::printf("[collect] calibration %s | IMU scale A %.4f B %.4f | wheel offset %.3f in | bias front %.2f left %.2f right %.2f in\n",
                calState == 1 ? "OK saved" : calState == 2 ? "RAN, NOT ALL IN RANGE OR NOT SAVED" : calib::loaded ? "loaded from SD" : "not run",
                calib::imuScale[0], calib::imuScale[1], calib::wheelOffset,
                localizer.mounts[0].biasIn, localizer.mounts[1].biasIn, localizer.mounts[2].biasIn);
    std::printf("[collect] now: lift M %.0f angle %.1f | dist front %.2f left %.2f right %.2f in | claw %d mm | heading %.1f x %.1f y %.1f | battery %.0f %%\n",
                liftMotorDeg(), dr4b::angle(), inchesOf(frontDist), inchesOf(leftDist), inchesOf(rightDist), static_cast<int>((rclaw::kSensorFitted ? rclaw::sensor().get() : 0)),
                p.theta, p.x, p.y, pros::battery::get_capacity());
    std::printf("[collect] claw stop %.0f mm\n", rclaw::kDriverStopMm);
    std::printf("[collect] lift points (%d):", static_cast<int>(points.size()));
    for (double v : points) std::printf(" %.0f", v);
    std::printf("\n");
}

inline void run() {
    chassis.cancelAllMotions();
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_COAST);
    dr4b::target() = NAN;
    dr4b::motors().set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
    loadPoints();
    {   // is there a card
        std::FILE* f = std::fopen("/usd/collect_probe.txt", "w");
        sdOk = f != nullptr;
        if (f) std::fclose(f);
    }

    lv_obj_t* label = lv_label_create(lv_screen_active());
    lv_obj_align(label, LV_ALIGN_TOP_LEFT, 6, 4);
    lv_label_set_text(label, "DATA COLLECT");

    int pick = 0;
    bool goingDown = false;
    std::uint32_t aSince = 0, rightSince = 0, lastScreen = 0, lastCtl = 0, lastDump = 0;
    char note[40] = "";
    while (true) {
        const std::uint32_t now = pros::millis();

        // ---- self calibration, A held for a second
        // With the self calibration switched off (calib::kSelfCalEnabled) A sets the claw stop distance
        // instead: press it with an object pulled fully in, the stop becomes that reading plus 15 mm.
        if (!calib::kSelfCalEnabled && controller.pressed(Button::A)) {
            const int mm = (rclaw::kSensorFitted ? rclaw::sensor().get() : 0);
            if (mm > 0 && mm < 500) {
                rclaw::kDriverStopMm = mm + 15.0;
                std::snprintf(note, sizeof note, "Claw stop = %.0f mm", rclaw::kDriverStopMm);
                controller.raw().rumble(".");
            } else std::snprintf(note, sizeof note, "Claw sensor: no reading");
        }
        if (!calib::kSelfCalEnabled || !controller.holding(Button::A)) aSince = 0;
        else if (aSince == 0) aSince = now;
        else if (now - aSince > 1000) {
            aSince = 0;
            lv_label_set_text(label, "CALIBRATING, keep clear.\nAbout 15 s.");
            controller.raw().print(0, 0, "Calibrating...      ");
            const bool ok = calib::run();
            {   // run() saves only when everything was in range. Was it written?
                std::FILE* f = std::fopen(calib::kFile, "r");
                calState = ok && f ? 1 : 2;
                if (f) std::fclose(f);
            }
            std::snprintf(note, sizeof note, "%s", calState == 1 ? "Calibration saved" : "Calibration NOT saved");
            dump();
            continue;
        }

        // ---- lift points
        if (controller.pressed(Button::Y) && points.size() < 16) {
            points.push_back(liftMotorDeg());
            savePoints();
            std::snprintf(note, sizeof note, "Saved point %d: M %.0f", static_cast<int>(points.size()), points.back());
            controller.raw().rumble(".");
            dump();
        }
        if (controller.pressed(Button::Left) && !points.empty()) {
            points.pop_back();
            savePoints();
            std::snprintf(note, sizeof note, "Deleted, %d left", static_cast<int>(points.size()));
        }
        if (!controller.holding(Button::Right)) rightSince = 0;
        else if (rightSince == 0) rightSince = now;
        else if (now - rightSince > 1000 && !points.empty()) {
            points.clear();
            savePoints();
            std::snprintf(note, sizeof note, "All lift points deleted");
        }
        const int last = static_cast<int>(points.size()) - 1;
        pick = std::clamp(pick, 0, std::max(last, 0));
        if (controller.pressed(Button::Up)) pick = std::min(pick + 1, std::max(last, 0));
        if (controller.pressed(Button::Down)) pick = std::max(pick - 1, 0);
        if (controller.pressed(Button::R2) && last >= 0) {
            dr4b::to(dr4b::liftForCrankTurn(points[pick] / dr4b::kMotorDegPerLiftDeg));
            goingDown = false;
        }
        if (controller.pressed(Button::R1)) {
            dr4b::to(dr4b::kLoader);
            goingDown = true;
        }
        if (goingDown && dr4b::angle() < dr4b::kLoader + 1.5) {
            dr4b::target() = NAN;
            goingDown = false;
        }

        // ---- lift by hand, claw, drive
        const int liftCmd = controller.holding(Button::X) ? 127 : controller.holding(Button::B) ? -127 : 0;
        if (liftCmd != 0) {
            dr4b::target() = NAN;
            goingDown = false;
        }
        if (std::isnan(dr4b::target())) {
            if (liftCmd == 0) dr4b::motors().brake();
            else dr4b::motors().move(liftCmd);
        }
        if (controller.holding(Button::L1)) rclaw::driveOpen();
        else if (controller.holding(Button::L2)) rclaw::driveClose();
        else rclaw::idle();
        const auto [l, r] = drive_mix::mix(controller.raw().get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y),
                                           controller.raw().get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        static int lNow = 0, rNow = 0;
        lNow = drive_mix::slew(lNow, l);
        rNow = drive_mix::slew(rNow, r);
        chassis.tank(lNow, rNow);

        // ---- Brain screen, 5 times a second
        if (now - lastScreen > 200) {
            lastScreen = now;
            const arc::Pose p = chassis.getPose();
            char buf[900];
            std::snprintf(buf, sizeof buf,
                "DATA COLLECT   SD card: %s   battery %.0f%%\n"
                "A = set claw stop (object in)   Y = save lift   LEFT = undo\n"
                "Lift  M %.0f   angle %.1f   CLAW MOTOR %.0f deg\n"
                "Dist  front %.2f   left %.2f   right %.2f in\n"
                "Claw  now %d mm   L1 stops under %.0f mm\n"
                "Pose  heading %.1f   x %.1f   y %.1f\n"
                "Cal: %s\n"
                " IMU %.4f %.4f   wheel %.3f\n"
                " bias F %.2f  L %.2f  R %.2f\n"
                "Lift points (R2 goes to #%d):\n%s\n"
                "%s",
                sdOk ? "yes" : "NO", pros::battery::get_capacity(),
                liftMotorDeg(), dr4b::angle(), rclaw::motorDeg(),
                inchesOf(frontDist), inchesOf(leftDist), inchesOf(rightDist),
                static_cast<int>((rclaw::kSensorFitted ? rclaw::sensor().get() : 0)), rclaw::kDriverStopMm,
                p.theta, p.x, p.y,
                calState == 1 ? "OK, saved" : calState == 2 ? (calib::lastFail[0] ? calib::lastFail : "ran, NOT saved") : calib::loaded ? "loaded from SD card" : "not run yet",
                calib::imuScale[0], calib::imuScale[1], calib::wheelOffset,
                localizer.mounts[0].biasIn, localizer.mounts[1].biasIn, localizer.mounts[2].biasIn,
                pick + 1, pointList().c_str(), note);
            lv_label_set_text(label, buf);
        }
        // ---- controller, one line at a time
        if (now - lastCtl > 150) {
            static int line = 0;
            lastCtl = now;
            if (line == 0) controller.raw().print(0, 0, "M%4.0f claw%7.0f  ", liftMotorDeg(), rclaw::motorDeg());   // claw motor degrees
            else if (line == 1) controller.raw().print(1, 0, "F%5.1f L%5.1f R%5.1f", inchesOf(frontDist), inchesOf(leftDist), inchesOf(rightDist));
            else controller.raw().print(2, 0, "%-19.19s", note[0] ? note : (calState == 1 ? "Cal saved" : "Cal: hold A 1s"));
            line = (line + 1) % 3;
        }
        if (now - lastDump > 2000) {
            lastDump = now;
            dump();
        }
        pros::delay(10);
    }
}
}  // namespace collect
