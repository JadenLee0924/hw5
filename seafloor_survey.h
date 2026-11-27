/*
 * STUDENT CODE - OPTIONAL - EDIT, REPLACE, OR DELETE
 */

#pragma once

#include <vector>

#include "mothership.h"

class SeafloorSurvey
{
public:
  void setRobotCount(int count);
  void recordDebris(Location location);
  int getSignalStrength(Location location) const;

  // bool hasDebris() const; // EXAMPLE

private:
  int countNear(int robot, int low, int high) const;
  std::unordered_map<int, std::vector<int>> debrisByRobot;
  int robotCount = 1;

  // int discoveriesRecorded = 0; // EXAMPLE
};
