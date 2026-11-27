/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>

namespace
{
  // How much depth one unit of signal is worth. TUNE THIS FIRST.
  constexpr long long SIGNAL_WEIGHT = 20000;

  // How far ahead another robot must be before paying SWITCH_COST.
  // Also sets how deep a cold robot is driven per visit. TUNE THIS SECOND.
  constexpr long long SWITCH_MARGIN = 2000;
}

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

int Search::leftOf(int robot) const
{
  return (robot - 1 + robotCount) % robotCount;
}

int Search::rightOf(int robot) const
{
  return (robot + 1) % robotCount;
}

void Search::buildReachableEnds()
{
  // One pass over the abyss list instead of rescanning it per robot.
  reachableEnd.assign(robotCount, TETHER_LENGTH);

  for (const Location &abyss : mothership.getAbysses())
  {
    if (abyss.robot < 0 || abyss.robot >= robotCount)
    {
      continue;
    }
    const int limit = std::min(TETHER_LENGTH, abyss.segment - 1);
    reachableEnd[abyss.robot] = std::min(reachableEnd[abyss.robot], limit);
  }
}

bool Search::isExhausted(int robot) const
{
  return mothership.getRobotPosition(robot) >= reachableEnd[robot];
}

long long Search::scoreRobot(int robot) const
{
  const int position = mothership.getRobotPosition(robot);
  const long long signal = seafloorSurvey.getSignalStrength(Location{robot, position});
  return signal * SIGNAL_WEIGHT - static_cast<long long>(position);
}

void Search::pushRobot(int robot)
{
  if (robot < 0 || robot >= robotCount || isExhausted(robot))
  {
    return;
  }
  ++stamp[robot];
  frontier.push(Candidate{scoreRobot(robot), robot, stamp[robot]});
}

int Search::popBestRobot()
{
  while (!frontier.empty())
  {
    const Candidate best = frontier.top();
    frontier.pop();

    if (best.stamp != stamp[best.robot]) // superseded entry
    {
      continue;
    }
    if (isExhausted(best.robot))
    {
      continue;
    }
    return best.robot;
  }
  return -1;
}

int Search::frontierLimit() const
{
  return std::max(4 * robotCount + 64, 1024);
}

void Search::compactFrontier()
{
  // Lazy invalidation leaves dead entries behind; rebuild so the heap
  // stays O(robotCount) for the 100k-robot case.
  std::priority_queue<Candidate> rebuilt;
  for (int robot = 0; robot < robotCount; ++robot)
  {
    if (isExhausted(robot))
    {
      continue;
    }
    ++stamp[robot];
    rebuilt.push(Candidate{scoreRobot(robot), robot, stamp[robot]});
  }
  frontier.swap(rebuilt);
}

SearchResult Search::findShipwreck()
{
  robotCount = mothership.getRobotCount();
  if (robotCount <= 0)
  {
    return SearchResult{false, Location{}};
  }

  seafloorSurvey.setRobotCount(robotCount);
  buildReachableEnds();
  stamp.assign(robotCount, 0);

  for (int robot = 0; robot < robotCount; ++robot)
  {
    pushRobot(robot);
  }

  while (true)
  {
    const int robot = popBestRobot();
    if (robot < 0)
    {
      break; // every path exhausted, wreck is not findable
    }

    mothership.switchToRobot(robot); // free if already active

    while (!isExhausted(robot))
    {
      const int room = reachableEnd[robot] - mothership.getRobotPosition(robot);
      const int step = std::min(MAX_SEGMENTS_PER_DRIVE, room);
      if (step <= 0)
      {
        break;
      }

      const DriveResult result = mothership.driveActiveRobot(step);

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{robot, mothership.getRobotPosition(robot)}};
      }

      if (result.reason == DriveStopReason::DebrisFound)
      {
        seafloorSurvey.recordDebris(Location{robot, mothership.getRobotPosition(robot)});
      }

      if (result.segmentsMoved <= 0)
      {
        // Defensive: never spin in place.
        reachableEnd[robot] = mothership.getRobotPosition(robot);
        break;
      }

      // Staying put is free, so re-check every drive. Only leave when
      // somebody else is better by more than the switch is worth.
      if (!frontier.empty() &&
          frontier.top().score > scoreRobot(robot) + SWITCH_MARGIN)
      {
        break;
      }
    }

    // Our debris finds changed the signal for us and both neighbors.
    pushRobot(robot);
    pushRobot(leftOf(robot));
    pushRobot(rightOf(robot));

    if (static_cast<int>(frontier.size()) > frontierLimit())
    {
      compactFrontier();
    }
  }

  return SearchResult{false, Location{}};
}