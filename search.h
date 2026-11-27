/*
 * STUDENT CODE - EDIT THIS FILE
 * Keep the class name and required interface.
 * Otherwise, add or change any data members or
 * member functions.
 */

#pragma once

#include <queue>
#include <vector>

#include "mothership.h"
#include "seafloor_survey.h"

class Search
{
public:
  explicit Search(Mothership &mothership); // REQUIRED

  SearchResult findShipwreck(); // REQUIRED

private:
  struct Candidate
  {
    long long score;
    int robot;
    unsigned stamp;

    // std::priority_queue is a MAX-heap on operator<
    bool operator<(const Candidate &other) const
    {
      if (score != other.score)
      {
        return score < other.score;
      }
      return robot > other.robot; // tie: prefer the lower robot index
    }
  };

  void buildReachableEnds();
  bool isExhausted(int robot) const;
  long long scoreRobot(int robot) const;
  void pushRobot(int robot);
  int popBestRobot();
  void compactFrontier();
  int frontierLimit() const;
  int leftOf(int robot) const;
  int rightOf(int robot) const;

  Mothership &mothership; // REQUIRED

  SeafloorSurvey seafloorSurvey;

  int robotCount = 0;
  std::vector<int> reachableEnd;  // last segment each robot may occupy
  std::vector<unsigned> stamp;    // lazy-invalidation counter per robot
  std::priority_queue<Candidate> frontier;
};