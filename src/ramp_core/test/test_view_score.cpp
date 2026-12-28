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
