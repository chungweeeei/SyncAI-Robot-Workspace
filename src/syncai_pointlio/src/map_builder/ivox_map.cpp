#include "syncai_pointlio/map_builder/ivox_map.h"

#include <cmath>
#include <cstdint>
#include <utility>

IVoxMap::IVoxMap(double grid_resolution, double voxel_resolution, std::size_t capacity, int nearby)
: m_inv_resolution(1.0 / grid_resolution),
  m_inv_voxel_resolution(1.0 / voxel_resolution),
  m_capacity(capacity)
{
  m_nearby.push_back(Key(0, 0, 0));
  if (nearby >= 6) {
    for (int axis = 0; axis < 3; axis++)
      for (int s : {-1, 1}) {
        Key k = Key::Zero();
        k(axis) = s;
        m_nearby.push_back(k);
      }
  }
  if (nearby >= 18) {
    // Edges: two axes off by one, the third zero.
    for (int a = 0; a < 3; a++)
      for (int b = a + 1; b < 3; b++)
        for (int sa : {-1, 1})
          for (int sb : {-1, 1}) {
            Key k = Key::Zero();
            k(a) = sa;
            k(b) = sb;
            m_nearby.push_back(k);
          }
  }
  if (nearby >= 26) {
    for (int sx : {-1, 1})
      for (int sy : {-1, 1})
        for (int sz : {-1, 1}) m_nearby.push_back(Key(sx, sy, sz));
  }
}

std::size_t IVoxMap::KeyHash::operator()(const Key & k) const
{
  // The usual spatial hash (Teschner et al. 2003), as faster-lio's hash_vec.
  return static_cast<std::size_t>(
    (static_cast<int64_t>(k.x()) * 73856093) ^ (static_cast<int64_t>(k.y()) * 471943) ^
    (static_cast<int64_t>(k.z()) * 83492791));
}

IVoxMap::Key IVoxMap::keyOf(const PointType & p) const
{
  return Key(
    static_cast<int>(std::floor(p.x * m_inv_resolution)),
    static_cast<int>(std::floor(p.y * m_inv_resolution)),
    static_cast<int>(std::floor(p.z * m_inv_resolution)));
}

IVoxMap::Key IVoxMap::voxelOf(const PointType & p) const
{
  return Key(
    static_cast<int>(std::floor(p.x * m_inv_voxel_resolution)),
    static_cast<int>(std::floor(p.y * m_inv_voxel_resolution)),
    static_cast<int>(std::floor(p.z * m_inv_voxel_resolution)));
}

void IVoxMap::addPoints(const PointVec & points, double stamp)
{
  for (const PointType & p : points) {
    // A voxel that already holds a point keeps it: first-wins. The refusal
    // still stamps the voxel as seen, which keeps it from forgetUnseen().
    const auto voxel = m_occupied_voxels.try_emplace(voxelOf(p), stamp);
    if (!voxel.second) {
      voxel.first->second = stamp;
      ++m_num_refused;
      continue;
    }
    const Key key = keyOf(p);
    auto it = m_grids.find(key);
    if (it == m_grids.end()) {
      m_lru.push_front(Grid{key, PointVec()});
      it = m_grids.emplace(key, m_lru.begin()).first;
    } else {
      m_lru.splice(m_lru.begin(), m_lru, it->second);
    }
    it->second->points.push_back(p);
    ++m_num_points;
  }
  // After the whole batch, not per point as upstream does: a grid created
  // by this scan is at the front and never the one dropped.
  while (m_grids.size() > m_capacity) {
    const Grid & oldest = m_lru.back();
    // Each voxel's one point lives in exactly one grid, so dropping the grid frees its voxels.
    for (const PointType & q : oldest.points) m_occupied_voxels.erase(voxelOf(q));
    m_num_points -= oldest.points.size();
    m_grids.erase(oldest.key);
    m_lru.pop_back();
    ++m_num_evicted;
  }
}

void IVoxMap::forgetUnseen(double now, double max_age)
{
  if (max_age <= 0.0) return;
  const double horizon = now - max_age;
  for (auto grid = m_lru.begin(); grid != m_lru.end();) {
    PointVec & points = grid->points;
    auto keep = points.begin();
    for (const PointType & q : points) {
      const auto voxel = m_occupied_voxels.find(voxelOf(q));
      if (voxel != m_occupied_voxels.end() && voxel->second < horizon) {
        m_occupied_voxels.erase(voxel);
        continue;
      }
      *keep++ = q;
    }
    const std::size_t dropped = static_cast<std::size_t>(points.end() - keep);
    points.erase(keep, points.end());
    m_num_points -= dropped;
    m_num_forgotten += dropped;
    if (points.empty()) {
      m_grids.erase(grid->key);
      grid = m_lru.erase(grid);
    } else {
      ++grid;
    }
  }
}

void IVoxMap::nearestSearch(
  const PointType & point, int k, double max_range, PointVec & nearest,
  std::vector<float> & distances) const
{
  nearest.clear();
  distances.clear();
  if (k <= 0) return;
  const float max_sq = static_cast<float>(max_range * max_range);
  const Key key = keyOf(point);
  // A bounded top-k: the k nearest so far, kept sorted by insertion, with the
  // acceptance radius shrunk to the k-th distance once there are k. This
  // used to collect every point under max_range (5 m, so practically every
  // point of the 7 grids: ~1000 a query on robot01's map) and partial_sort
  // them, ~2.6x this one's time at 800 - 3000 candidates in a host benchmark
  // (2026-11-06) and growing with the grids' population. Same k nearest,
  // ties aside.
  // Fully sorted, where upstream only puts the nearest first: the callers
  // read the k-th distance for the sqrt(5) m gate and points_near[0] as the
  // nearest.
  const std::size_t k_size = static_cast<std::size_t>(k);
  std::vector<std::pair<float, const PointType *>> best;
  best.reserve(k_size);
  float worst = max_sq;
  for (const Key & delta : m_nearby) {
    auto it = m_grids.find(key + delta);
    if (it == m_grids.end()) continue;
    for (const PointType & q : it->second->points) {
      const float d = sq_dist(q, point);
      if (d >= worst) continue;
      // Not full: grow by one. Full: the last (farthest) slot is overwritten.
      if (best.size() < k_size) best.emplace_back();
      std::size_t j = best.size() - 1;
      while (j > 0 && best[j - 1].first > d) {
        best[j] = best[j - 1];
        --j;
      }
      best[j] = {d, &q};
      if (best.size() == k_size) worst = best.back().first;
    }
  }
  nearest.reserve(best.size());
  distances.reserve(best.size());
  for (const auto & c : best) {
    nearest.push_back(*c.second);
    distances.push_back(c.first);
  }
}
