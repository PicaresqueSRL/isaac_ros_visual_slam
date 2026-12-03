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

#include "pq_cuvslam/impl/landmark_map.hpp"

#include <algorithm>
#include <cmath>

namespace pq
{
namespace visual_slam
{

namespace
{

// 21 bits per axis (+-1M cells: +-52 km at 5 cm).
uint64_t CellKey(const tf2::Vector3 & p, double cell_m)
{
  uint64_t key = 0;
  for (int k = 0; k < 3; ++k) {
    const double c = std::clamp(std::floor(p[k] / cell_m), -1048576.0, 1048575.0);
    key = (key << 21) | (static_cast<uint64_t>(static_cast<int64_t>(c) + 1048576) & 0x1FFFFF);
  }
  return key;
}

}  // namespace

LandmarkMap::LandmarkMap(double cell_m, size_t max_cells, uint64_t keep_frames)
: cell_m_(cell_m), max_cells_(max_cells), keep_frames_(std::max<uint64_t>(keep_frames, 1)) {}

void LandmarkMap::Add(
  const std::vector<std::pair<uint64_t, tf2::Vector3>> & landmarks,
  const tf2::Transform & pose)
{
  ++frame_;
  for (const auto & [id, position] : landmarks) {
    active_[id] = Active{pose * position, frame_};
  }
  // Landmarks no longer tracked go to the grid (checked every keep_frames / 3 frames).
  if (frame_ % std::max<uint64_t>(keep_frames_ / 3, 1) == 0 && frame_ > keep_frames_) {
    CommitOlderThan(frame_ - keep_frames_);
  }
}

void LandmarkMap::Commit(const tf2::Vector3 & position)
{
  const uint64_t key = CellKey(position, cell_m_);
  if (cells_.size() < max_cells_ || cells_.count(key)) {
    cells_.emplace(key, position);
  }
}

void LandmarkMap::CommitOlderThan(uint64_t frame)
{
  for (auto it = active_.begin(); it != active_.end(); ) {
    if (it->second.seen <= frame) {
      Commit(it->second.position);
      it = active_.erase(it);
    } else {
      ++it;
    }
  }
}

void LandmarkMap::NewTracker()
{
  // The ids of the new tracker start again: the current landmarks go to the grid.
  CommitOlderThan(frame_);
}

void LandmarkMap::Clear()
{
  active_.clear();
  cells_.clear();
  frame_ = 0;
}

std::vector<tf2::Vector3> LandmarkMap::Points() const
{
  std::vector<tf2::Vector3> out;
  out.reserve(Size());
  for (const auto & kv : cells_) {
    out.push_back(kv.second);
  }
  for (const auto & kv : active_) {
    out.push_back(kv.second.position);
  }
  return out;
}

}  // namespace visual_slam
}  // namespace pq
