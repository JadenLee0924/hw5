/*
 * STUDENT CODE
 */

#include "seafloor_survey.h"

#include <algorithm>

void SeafloorSurvey::setRobotCount(int count)
{
  robotCount = (count > 0) ? count : 1;
}

void SeafloorSurvey::recordDebris(Location location)
{
  std::vector<int> &segments = debrisByRobot[location.robot];

  // A robot only ever moves outward, so appending keeps this sorted
  // with no sort call. Guard against recording the same spot twice.
  if (segments.empty() || segments.back() < location.segment)
  {
    segments.push_back(location.segment);
  }
}

int SeafloorSurvey::countNear(int robot, int low, int high) const
{
  const auto entry = debrisByRobot.find(robot);
  if (entry == debrisByRobot.end())
  {
    return 0;
  }

  const std::vector<int> &segments = entry->second;
  const auto first = std::lower_bound(segments.begin(), segments.end(), low);
  const auto last = std::upper_bound(segments.begin(), segments.end(), high);
  return static_cast<int>(last - first);
}

int SeafloorSurvey::getSignalStrength(Location location) const
{
  const int low = location.segment - SIGNAL_RANGE;
  const int high = location.segment + SIGNAL_RANGE;

  // Robots sit in a circle, so neighbors wrap around.
  const int left = (location.robot - 1 + robotCount) % robotCount;
  const int right = (location.robot + 1) % robotCount;

  int total = countNear(location.robot, low, high);
  if (left != location.robot)
  {
    total += countNear(left, low, high);
  }
  if (right != location.robot && right != left)
  {
    total += countNear(right, low, high);
  }
  return total;
}