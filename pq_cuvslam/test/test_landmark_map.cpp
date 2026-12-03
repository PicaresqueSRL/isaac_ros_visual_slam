// Copyright (c) 2026 Picaresque SRL
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
// http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>
#include <utility>
#include <vector>

#include "pq_cuvslam/impl/landmark_map.hpp"

namespace
{

using pq::visual_slam::LandmarkMap;
using Landmarks = std::vector<std::pair<uint64_t, tf2::Vector3>>;

const tf2::Transform kIdentity = tf2::Transform::getIdentity();

TEST(LandmarkMap, KeepsTheLastPositionOfEachLandmark)
{
  LandmarkMap map;
  map.Add({{1, {1, 0, 0}}, {2, {2, 0, 0}}}, kIdentity);
  map.Add({{1, {1.5, 0, 0}}}, kIdentity);
  ASSERT_EQ(map.Size(), 2u);
  double sum = 0;
  for (const auto & p : map.Points()) {
    sum += p.x();
  }
  EXPECT_DOUBLE_EQ(sum, 3.5);
}

TEST(LandmarkMap, AppliesThePoseOfTheFrame)
{
  LandmarkMap map;
  // Landmark 2 m ahead of the base, base at x = 10 m turned by 90 deg: the landmark is at y = 2.
  tf2::Quaternion q;
  q.setRPY(0, 0, M_PI / 2);
  map.Add({{7, {2, 0, 0}}}, tf2::Transform(q, {10, 0, 0}));
  const auto points = map.Points();
  ASSERT_EQ(points.size(), 1u);
  EXPECT_NEAR(points[0].x(), 10.0, 1e-9);
  EXPECT_NEAR(points[0].y(), 2.0, 1e-9);
}

TEST(LandmarkMap, NewTrackerDoesNotOverwrite)
{
  LandmarkMap map;
  map.Add({{1, {1, 0, 0}}}, kIdentity);
  map.NewTracker();
  map.Add({{1, {5, 0, 0}}}, kIdentity);
  EXPECT_EQ(map.Size(), 2u);
}

TEST(LandmarkMap, KeepsTheLandmarksNoLongerTracked)
{
  // 300 frames of 10 new landmarks each, 1 m apart: none is lost.
  LandmarkMap map(0.05, 100000, 9);
  for (uint64_t frame = 0; frame < 300; ++frame) {
    Landmarks lms;
    for (uint64_t k = 0; k < 10; ++k) {
      lms.push_back({frame * 10 + k, {static_cast<double>(frame), static_cast<double>(k), 0}});
    }
    map.Add(lms, kIdentity);
  }
  EXPECT_EQ(map.Size(), 3000u);
}

TEST(LandmarkMap, OnePointPerCell)
{
  LandmarkMap map(0.05, 100000, 3);
  map.Add({{1, {1.001, 0, 0}}, {2, {1.002, 0, 0}}}, kIdentity);   // same 5 cm cell
  for (int k = 0; k < 6; ++k) {
    map.Add({}, kIdentity);
  }
  EXPECT_EQ(map.Size(), 1u);
}

TEST(LandmarkMap, StopsGrowingWhenFull)
{
  LandmarkMap map(0.05, 50, 3);
  for (uint64_t frame = 0; frame < 30; ++frame) {
    Landmarks lms;
    for (uint64_t k = 0; k < 10; ++k) {
      lms.push_back({frame * 10 + k, {static_cast<double>(frame), static_cast<double>(k), 0}});
    }
    map.Add(lms, kIdentity);
  }
  EXPECT_TRUE(map.Full());
  // The first landmarks stay.
  size_t first = 0;
  for (const auto & p : map.Points()) {
    first += p.x() == 0.0;
  }
  EXPECT_EQ(first, 10u);
}

}  // namespace
