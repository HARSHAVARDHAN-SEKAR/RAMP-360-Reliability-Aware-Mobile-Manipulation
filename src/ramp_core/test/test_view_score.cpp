// SPDX-License-Identifier: Apache-2.0
#include "ramp_core/view_score.hpp"
#include <gtest/gtest.h>
TEST(ViewScore, CenteringAndWideView) {
  auto centered = ramp::scoreTopDownView(.30,0,0,.043,.10,0);
  auto offset = ramp::scoreTopDownView(.30,.12,0,.043,.10,0);
  auto wide = ramp::scoreTopDownView(.42,0,0,.043,.10,0);
  EXPECT_GT(centered.visibility, offset.visibility);
  EXPECT_GT(wide.visibility, centered.visibility);
  EXPECT_GT(centered.information, wide.information);
  EXPECT_GE(centered.visibility, 0.0);
  EXPECT_LE(centered.visibility, 1.0);
}
TEST(ViewScore, CostsAndBadInputs) {
  EXPECT_GT(ramp::scoreTopDownView(.3,0,0,.043,.05,0).utility,
            ramp::scoreTopDownView(.3,0,0,.043,.05,4).utility);
  EXPECT_THROW(ramp::scoreTopDownView(0,0,0,.043,.05,0), std::invalid_argument);
  EXPECT_EQ(ramp::scoreTopDownView(.1,0,0,.5,.05,0).visibility,0);
}

#include "ramp_core/view_retry_guard.hpp"
TEST(ViewRetryGuard, BudgetAndRepeatedConfigurations) {
  ramp::ViewRetryGuard guard;
  ramp::ViewAttempt a{0,0,0,{0,0,0,0,0,0}};
  EXPECT_TRUE(guard.remember(a,.9,1));
  EXPECT_FALSE(guard.remember(a,.9,1));
  auto near = a; near.x=.04; near.joints[0]=.08;
  EXPECT_FALSE(guard.allows(near,.9,1));
  auto other = a; other.joints[0]=.2;
  EXPECT_TRUE(guard.remember(other,.9,1));
  EXPECT_FALSE(guard.budgetAvailable());
  EXPECT_FALSE(guard.allows(ramp::ViewAttempt{1,1,1,{}},.9,1));
}
TEST(ViewRetryGuard, VisibilityUtilityAndChangedBase) {
  ramp::ViewRetryGuard guard;
  ramp::ViewAttempt a{0,0,0,{}};
  EXPECT_FALSE(guard.remember(a,.74,1));
  EXPECT_FALSE(guard.remember(a,.9,0));
  EXPECT_TRUE(guard.remember(a,.9,1));
  a.x=.2;
  EXPECT_TRUE(guard.remember(a,.9,1));
  EXPECT_EQ(guard.count(),2u);
}
