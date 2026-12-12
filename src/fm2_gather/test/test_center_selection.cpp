#include <gtest/gtest.h>
#include "fastmarching/fm2/gather.hpp"

TEST(GatherCenter, RejectsUnreachableOrOccupiedCells)
{
  nDGridMap<FMCell, 2> grid;
  grid.resize({ 3, 1 });
  Gather gather(1, .5, 1., 0., 0., 3, 1);
  for (int i = 0; i < 3; ++i)
  {
    grid.getCell(i).setOccupancy(true);
    grid.getCell(i).setValue(std::numeric_limits<double>::infinity());
  }
  EXPECT_EQ(-1, gather.getMinIdx(grid));
  grid.getCell(0).setValue(std::numeric_limits<double>::quiet_NaN());
  grid.getCell(1).setValue(0.);
  grid.getCell(1).setOccupancy(false);
  EXPECT_EQ(-1, gather.getMinIdx(grid));
  grid.getCell(2).setValue(20000000.);
  EXPECT_EQ(2, gather.getMinIdx(grid));
  grid.getCell(0).setValue(3.);
  EXPECT_EQ(0, gather.getMinIdx(grid));
}

int main(int argc, char** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
