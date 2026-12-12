/*
 * STUDENT CODE - EDIT THIS FILE
 */

#include "search.h"

#include <algorithm>
#include <queue>

namespace
{
  const int MIN_BURST = 1000;  // always drive at least this far per visit
  const int MAX_BURST = 20000; // cap so one robot can't hog the search

  struct Entry
  {
    int signal;
    int pos;
    int robot;
    unsigned version;
  };

  // priority_queue is a max-heap: "less" means lower priority
  struct LowerPriority
  {
    bool operator()(const Entry &a, const Entry &b) const
    {
      if (a.signal != b.signal)
        return a.signal < b.signal; // more signal first
      return a.pos > b.pos;         // then shallower first
    }
  };
}

Search::Search(Mothership &mothership)
    : mothership(mothership)
{
}

int Search::countInRange(const std::vector<int> &v, int lo, int hi)
{
  auto first = std::lower_bound(v.begin(), v.end(), lo);
  auto last = std::upper_bound(v.begin(), v.end(), hi);
  return static_cast<int>(last - first);
}

int Search::signalAt(int robot, int pos) const
{
  const int n = static_cast<int>(debris.size());
  const int lo = pos - SIGNAL_RANGE;
  const int hi = pos + SIGNAL_RANGE;

  const int left = (robot + n - 1) % n;
  const int right = (robot + 1) % n;

  int total = countInRange(debris[robot], lo, hi);
  if (left != robot)
    total += countInRange(debris[left], lo, hi);
  if (right != robot && right != left)
    total += countInRange(debris[right], lo, hi);
  return total;
}

SearchResult Search::findShipwreck()
{
  const int n = mothership.getRobotCount();
  debris.assign(n, std::vector<int>());

  // Last safe segment for each robot (one before its first abyss)
  std::vector<int> limit(n, TETHER_LENGTH);
  for (const Location &a : mothership.getAbysses())
  {
    limit[a.robot] = std::min(limit[a.robot], a.segment - 1);
  }

  std::vector<unsigned> version(n, 0);
  std::priority_queue<Entry, std::vector<Entry>, LowerPriority> pq;

  auto pushRobot = [&](int r)
  {
    int pos = mothership.getRobotPosition(r);
    if (pos >= limit[r])
      return; // exhausted
    ++version[r];
    pq.push(Entry{signalAt(r, pos), pos, r, version[r]});
  };

  for (int r = 0; r < n; ++r)
    pushRobot(r);

  int active = -1;

  while (!pq.empty())
  {
    Entry top = pq.top();
    pq.pop();
    if (top.version != version[top.robot])
      continue; // stale entry

    const int r = top.robot;
    if (active != r)
    {
      mothership.switchToRobot(r);
      active = r;
    }

    int pos = mothership.getRobotPosition(r);
    const int start = pos;

    while (pos < limit[r])
    {
      DriveResult result = mothership.driveActiveRobot(
          std::min(MAX_SEGMENTS_PER_DRIVE, limit[r] - pos));
      pos = mothership.getRobotPosition(r);

      if (result.reason == DriveStopReason::ShipwreckFound)
      {
        return SearchResult{true, Location{r, pos}};
      }
      if (result.reason == DriveStopReason::DebrisFound)
      {
        if (debris[r].empty() || debris[r].back() != pos)
          debris[r].push_back(pos);
      }

      const int driven = pos - start;
      if (driven >= MAX_BURST)
        break;
      if (driven >= MIN_BURST && signalAt(r, pos) == 0)
        break;
    }

    // New debris on r changes its neighbors' signals too
    pushRobot((r + n - 1) % n);
    pushRobot((r + 1) % n);
    pushRobot(r);
  }

  return SearchResult{false, Location{}};
}
