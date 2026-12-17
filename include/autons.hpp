#pragma once

namespace Auton {

void ramseteLqrTestRoutine();
void ramseteLqrTauTest();

// 15 s match autons (src/match_autons.cpp). 1 = back on our Alliance Station wall, 2 = back on the
// wall to the driver's right (red: audience wall, blue: far wall).
void matchRed1();
void matchRed2();
void matchBlue1();
void matchBlue2();
void matchRed1Wall();
void matchRed2Wall();
void matchBlue1Wall();
void matchBlue2Wall();
void matchRed1WallOnly();
void matchRed2WallOnly();
void matchBlue1WallOnly();
void matchBlue2WallOnly();
void matchRed1Safe();
void matchRed2Safe();
void matchBlue1Safe();
void matchBlue2Safe();
void matchCornerBlueWall();
void matchCornerAudienceWall();
void matchCornerRedWall();
void matchCornerFarWall();

}
