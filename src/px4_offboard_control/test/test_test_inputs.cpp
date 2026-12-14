#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "px4_offboard_control/test_inputs.hpp"

using px4_offboard_control::DelayLine;
using px4_offboard_control::DropoutSchedule;
using px4_offboard_control::ReferenceSteps;

TEST(ReferenceSteps, OffsetIsZeroBeforeFirstStepAndHeldAfterEach)
{
  const auto s = ReferenceSteps::fromFlat({2.0, 5.0}, {0.0, 0.0, 1.0, 2.0, 0.0, 1.0});
  EXPECT_EQ(s.size(), 2u);
  EXPECT_EQ(s.indexAt(1.99), -1);
  EXPECT_TRUE(s.offsetAt(0.0).isZero());
  EXPECT_EQ(s.indexAt(2.0), 0);
  EXPECT_DOUBLE_EQ(s.offsetAt(3.0).z(), 1.0);
  EXPECT_DOUBLE_EQ(s.offsetAt(3.0).x(), 0.0);
  EXPECT_EQ(s.indexAt(5.0), 1);
  EXPECT_DOUBLE_EQ(s.offsetAt(100.0).x(), 2.0);
  EXPECT_DOUBLE_EQ(s.lastTime(), 5.0);
}

TEST(ReferenceSteps, EmptyByDefault)
{
  const ReferenceSteps s = ReferenceSteps::fromFlat({}, {});
  EXPECT_TRUE(s.empty());
  EXPECT_TRUE(s.offsetAt(10.0).isZero());
  EXPECT_DOUBLE_EQ(s.lastTime(), 0.0);
}

TEST(ReferenceSteps, RejectsMalformedInput)
{
  EXPECT_THROW(ReferenceSteps::fromFlat({1.0}, {0.0, 1.0}), std::invalid_argument);
  EXPECT_THROW(ReferenceSteps::fromFlat({2.0, 1.0}, {0, 0, 0, 0, 0, 0}), std::invalid_argument);
  EXPECT_THROW(ReferenceSteps::fromFlat({-1.0}, {0, 0, 0}), std::invalid_argument);
  EXPECT_THROW(ReferenceSteps::fromFlat({1.0}, {0, 0, NAN}), std::invalid_argument);
}

TEST(DropoutSchedule, DropsTheEndOfEveryPeriod)
{
  DropoutSchedule d;
  EXPECT_FALSE(d.enabled());
  EXPECT_FALSE(d.active(4.9));
  d.period_s = 5.0;
  d.duration_s = 0.4;
  EXPECT_TRUE(d.enabled());
  EXPECT_FALSE(d.active(-1.0));
  EXPECT_FALSE(d.active(0.0));
  EXPECT_FALSE(d.active(4.59));
  EXPECT_TRUE(d.active(4.61));
  EXPECT_TRUE(d.active(4.99));
  EXPECT_FALSE(d.active(5.01));
  EXPECT_TRUE(d.active(9.7));
  d.duration_s = 6.0;  // longer than the period: rejected
  EXPECT_FALSE(d.enabled());
  EXPECT_FALSE(d.active(4.99));
}

TEST(DelayLine, DelaysByFixedNumberOfSamplesWithoutGaps)
{
  DelayLine<int> line(3);
  EXPECT_EQ(line.delay(), 3u);
  // Until full, the oldest sample is repeated.
  EXPECT_EQ(line.push(1), 1);
  EXPECT_EQ(line.push(2), 1);
  EXPECT_EQ(line.push(3), 1);
  EXPECT_EQ(line.push(4), 1);
  EXPECT_EQ(line.push(5), 2);
  EXPECT_EQ(line.push(6), 3);
  EXPECT_EQ(line.size(), 4u);
  line.clear();
  EXPECT_EQ(line.size(), 0u);
  EXPECT_EQ(line.push(7), 7);
}

TEST(DelayLine, ZeroDelayPassesThrough)
{
  DelayLine<int> line;
  EXPECT_EQ(line.push(1), 1);
  EXPECT_EQ(line.push(2), 2);
}
