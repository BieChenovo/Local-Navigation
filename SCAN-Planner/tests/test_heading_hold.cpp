// Standalone regression test, no ROS or SDK.
#include "plan_manage/heading_hold.h"
#include <cassert>
#include <initializer_list>
#include <limits>

using scan_planner::HeadingHold;

int main()
{
  constexpr double enter = .35, resume = .26;
  assert(HeadingHold::valid(enter, resume));
  assert(HeadingHold::valid(enter, enter));
  assert(!HeadingHold::valid(enter, .36));
  for (double bad : {0., -.1, std::numeric_limits<double>::infinity(),
                     std::numeric_limits<double>::quiet_NaN()})
  {
    assert(!HeadingHold::valid(enter, bad));
    assert(!HeadingHold::valid(bad, resume));
  }

  for (double sign : {-1., 1.})
  {
    HeadingHold hold;
    assert(!hold.update(sign * enter, enter, resume));
    assert(hold.update(sign * .36, enter, resume));
    for (double angle : {.34, .36, .33, .35, .27})
      assert(hold.update(sign * angle, enter, resume));
    assert(!hold.update(sign * resume, enter, resume));
    assert(!hold.update(sign * .34, enter, resume));
    assert(hold.update(sign * .4, enter, resume));
    hold.reset();
    assert(!hold.update(sign * .30, enter, resume));

    for (double angle : {.4, .35, .36, .34, .2, .26, 0.})
      assert(hold.update(sign * angle, enter, enter) == (angle > enter));
  }
}
