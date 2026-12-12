#include <gtest/gtest.h>
#include "fm_escape.h"
using namespace graph_planner::escape;

class Escape : public testing::Test
{
protected:
  Map map{ 100, 100, 0.05, 0, 0, 0 };
  Pose start;
  unsigned x = 0, y = 0;
  void SetUp() override
  {
    for (int j = 0; j < 100; ++j)
      map.setCost(19, j, costmap_2d::LETHAL_OBSTACLE);
    start.pose.position.x = 1.32;
    start.pose.position.y = 2.525;
  }
  bool attempt(double floor = .31)
  {
    return findExit(
        map, start, floor, .33, [](unsigned i, unsigned) { return i >= 27; }, x, y);
  }
};

TEST_F(Escape, ReturnsToNormalAndPreservesCosts)
{
  map.setCost(26, 50, 253);
  ASSERT_TRUE(attempt());
  EXPECT_EQ(27u, x);
  EXPECT_EQ(50u, y);
  EXPECT_EQ(253, map.getCost(26, 50));
  EXPECT_FALSE(attempt(.33));
  EXPECT_FALSE(attempt(0));
}
TEST_F(Escape, RejectsCollisionUnknownAndFreeStart)
{
  start.pose.position.x = 1.30;
  EXPECT_FALSE(attempt());
  start.pose.position.x = 1.32;
  map.setCost(27, 50, 255);
  EXPECT_FALSE(attempt());
  map.setCost(27, 50, 0);
  start.pose.position.x = 1.38;
  EXPECT_FALSE(attempt());
}
TEST_F(Escape, RejectsBlockedExitAndInwardMotion)
{
  geometry_msgs::Point end = start.pose.position;
  end.x = 1.315;
  EXPECT_FALSE(segment(map, start.pose.position, end, .31, .33, true));
  for (int j = 0; j < 100; ++j)
    map.setCost(33, j, 254);
  EXPECT_FALSE(attempt());
}
TEST_F(Escape, ChecksSegmentInterior)
{
  geometry_msgs::Point a, b;
  a.x = b.x = 2.5;
  a.y = 2.36;
  b.y = 2.69;
  map.setCost(56, 50, 254);
  ASSERT_GT(clearance(map, a.x, a.y, .33), .31);
  ASSERT_GT(clearance(map, b.x, b.y, .33), .31);
  EXPECT_FALSE(segment(map, a, b, .31, .33, false));
}
int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
