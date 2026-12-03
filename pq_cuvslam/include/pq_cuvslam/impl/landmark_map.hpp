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
//
// Landmarks of the odometry accumulated over the run, for the visualization. In every frame
// cuVSLAM gives the landmarks it tracked (GetLastLandmarks: in the rig frame of that frame,
// although its API documents the world frame); they are moved to the odom frame with a pose given
// per frame:
//   - the odometry pose: the landmarks fit the odometry trajectory;
//   - the guarded pose, only for the frames the health check accepted: the landmarks fit the
//     guarded trajectory, also after a rejected jump.
// A landmark still tracked keeps its last position (by id). A landmark not seen for keep_frames
// frames is moved to a grid of cell_m cells (one point per cell), kept for the whole run: its size
// grows with the explored space, not with the length of the run. Above max_cells new cells are
// not added (the first part of the run stays).
// The SLAM map cloud (landmarks_cloud) is in the map frame and fits neither after a jump.

#ifndef PQ_CUVSLAM__IMPL__LANDMARK_MAP_HPP_
#define PQ_CUVSLAM__IMPL__LANDMARK_MAP_HPP_

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "tf2/LinearMath/Transform.hpp"

namespace pq
{
namespace visual_slam
{

class LandmarkMap
{
public:
  explicit LandmarkMap(
    double cell_m = 0.05, size_t max_cells = 200000, uint64_t keep_frames = 90);

  // Landmarks of one frame: (id, position in the base frame), moved with the pose of the frame.
  void Add(
    const std::vector<std::pair<uint64_t, tf2::Vector3>> & landmarks,
    const tf2::Transform & pose);

  // The tracker was reset: its landmark ids start again (the points seen so far stay).
  void NewTracker();

  void Clear();
  size_t Size() const {return active_.size() + cells_.size();}
  bool Full() const {return cells_.size() >= max_cells_;}
  std::vector<tf2::Vector3> Points() const;

private:
  struct Active
  {
    tf2::Vector3 position;
    uint64_t seen;
  };
  void Commit(const tf2::Vector3 & position);
  void CommitOlderThan(uint64_t frame);

  double cell_m_;
  size_t max_cells_;
  uint64_t keep_frames_;
  uint64_t frame_ = 0;
  std::unordered_map<uint64_t, Active> active_;          // tracked landmarks, by id
  std::unordered_map<uint64_t, tf2::Vector3> cells_;     // landmarks no longer tracked
};

}  // namespace visual_slam
}  // namespace pq

#endif  // PQ_CUVSLAM__IMPL__LANDMARK_MAP_HPP_
