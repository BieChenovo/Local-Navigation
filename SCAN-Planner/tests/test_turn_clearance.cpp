#include "plan_manage/turn_clearance.h"
#include <array>
#include <cassert>

int main()
{
  using namespace scan_planner::turn;
  std::array<std::uint8_t, 360> bins{};
  auto free_map = [](double) { return 0; };
  classify({}, .25, .18, 0., free_map, bins);
  for (auto v : bins) assert(v == CLEAR);

  // Outside the initial and final footprint, but in the intermediate arc.
  classify({{.27, .27, BLOCKED}}, .25, .18, 0., free_map, bins);
  assert(bins[0] == CLEAR && bins[90] == CLEAR);
  assert(bins[45] == BLOCKED && bins[225] == BLOCKED);
  classify({{-.27, -.27, UNKNOWN}, {0, 0, UNKNOWN}}, .25, .18, 0., free_map, bins);
  assert(bins[45] == UNKNOWN && bins[0] == CLEAR && bins[90] == CLEAR);
  classify({{0, 0, BLOCKED}}, .25, .18, 0., free_map, bins);
  for (auto v : bins) assert(v == BLOCKED);
  classify({}, .25, .18, 0., [](double a) {return a < .1 ? -1 : 1;}, bins);
  assert(bins[0] == OUTSIDE && bins[180] == OUTSIDE && bins[90] == BLOCKED);
}
