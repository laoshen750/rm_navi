/*
负责三维到二维投影以及可通行性分类
*/

#include <rog_map/projection_layer.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <queue>
#include <limits>

namespace rog_map {
namespace {
// 从start开始经过了多少毫秒
double elapsedMs(const std::chrono::steady_clock::time_point & start)
{
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
}

// 核心的语义判断逻辑
CellType classifyCell(
  const ColumnStats & stats, CellData & cell, const ProjectionLayerConfig & config, double resolution)
{
  const int min_observed = std::max(1, config.min_observed_voxels);
  cell.confidence = static_cast<float>(
    std::clamp(static_cast<double>(stats.observed_count) / static_cast<double>(min_observed), 0.0, 1.0));

  if (stats.observed_count < min_observed) {
    cell.raw_reason = ProjectionClassReason::INSUFFICIENT_OBSERVATION;
    cell.traversable = 0U;
    return CellType::UNKNOWN;
  }

  if (stats.occupied_count == 0) {
    cell.raw_reason = ProjectionClassReason::EMPTY_COLUMN;
    cell.traversable = 1U;
    return CellType::FREE;
  }

  const bool valid_occupied_span = stats.occupied_z_index_min <= stats.occupied_z_index_max &&
                                   std::isfinite(stats.occupied_z_min_abs) &&
                                   std::isfinite(stats.occupied_z_max_abs);
  if (!valid_occupied_span) {
    cell.raw_reason = ProjectionClassReason::AMBIGUOUS_OCCUPIED;
    cell.traversable = 0U;
    return CellType::OCCUPIED;
  }

  // thin_surface
  const int span_steps = stats.occupied_z_index_max - stats.occupied_z_index_min;
  const double height_delta = static_cast<double>(span_steps) * resolution;
  cell.occupied_z_min_abs = static_cast<float>(stats.occupied_z_min_abs);
  cell.occupied_z_max_abs = static_cast<float>(stats.occupied_z_max_abs);
  cell.height_delta = static_cast<float>(height_delta);

  if (height_delta <= config.surface_height_delta_max) {
    cell.vertical_occupancy_ratio = 1.0F;
    cell.raw_reason = ProjectionClassReason::THIN_SURFACE;
    cell.traversable = 1U;
    return CellType::PASSABLE;
  }

  // 高度跨度大且垂直占据率高 -- OCCUPIED
  const double vertical_occupancy_ratio =
    std::clamp((static_cast<double>(stats.occupied_count - 1) * resolution) / height_delta, 0.0, 1.0);
  cell.vertical_occupancy_ratio = static_cast<float>(vertical_occupancy_ratio);

  if (height_delta >= config.wall_height_delta_min &&
      vertical_occupancy_ratio >= config.wall_occupancy_ratio_min) {
    cell.raw_reason = ProjectionClassReason::SOLID_VERTICAL_WALL;
    cell.traversable = 0U;
    return CellType::OCCUPIED;
  }

  // 高度跨度处于隧道范围且垂直占据率低
  if (height_delta >= config.tunnel_height_delta_min && height_delta <= config.tunnel_height_delta_max &&
      vertical_occupancy_ratio <= config.tunnel_occupancy_ratio_max) {
    cell.raw_reason = ProjectionClassReason::HOLLOW_TUNNEL;
    cell.traversable = 1U;
    return CellType::PASSABLE;
  }

  // 不明确情况直接返回OCCUPIED
  cell.raw_reason = ProjectionClassReason::AMBIGUOUS_OCCUPIED;
  cell.traversable = 0U;
  return CellType::OCCUPIED;
}
}  // namespace

// 将二维投影层的窗口与三维地图窗口同步
ProjectionSlideResult ProjectionLayer::syncSlidingWindow(int width,
  int height,
  double resolution,
  const Eigen::Vector2i & min_id,  // 2D窗口左下角在全局栅格下的整数索引
  const Eigen::Vector2d & origin,  // 原点坐标（2D窗口左下角）
  const ProjectionLayerConfig & config)
{
  if (width <= 0 || height <= 0 || resolution <= 0.0 || width % 2 == 0 || height % 2 == 0) {
    throw std::invalid_argument(
      "ProjectionLayer sliding window requires positive odd dimensions and resolution");
  }

  ProjectionSlideResult result;
  current_config_ = config;
  // 以栅格数为单位
  const Vec3i half_size(width / 2, height / 2, 0);
  // 窗口中心格的全局索引
  const Vec3i center_id(min_id.x() + half_size.x(), min_id.y() + half_size.y(), 0);
  // 中心格的世界坐标
  Vec3f center_pos;  

  if (!initialized_) {
    width_ = width;
    height_ = height;
    resolution_ = resolution;
    origin_ = origin;
    cell_buffer_.assign(static_cast<size_t>(width_) * static_cast<size_t>(height_), CellData{});
    cells_.assign(cell_buffer_.size(), CellData{});
    values_.assign(cell_buffer_.size(), 255U);
    mask_.assign(cell_buffer_.size(), config.unknown_as_occupied ? 0U : 1U);
    initSlidingMap(half_size, resolution, true, 0.0, Vec3f::Zero());
    globalIndexToPos(center_id, center_pos);
    updateLocalMapOriginAndBound(center_pos, center_id);
    initialized_ = true;
    view_rebuild_required_ = true;
    resetLocalMap();
    result.full_refresh_required = true;
    result.dirty_columns.resize(cell_buffer_.size());
    for (size_t i = 0; i < result.dirty_columns.size(); ++i) {
      result.dirty_columns[i] = static_cast<int>(i);
    }
    return result;
  }

  if (width_ != width || height_ != height || std::abs(resolution_ - resolution) > 1.0e-9 ||
      (sc_.map_size_i - Vec3i(width, height, 1)).cwiseAbs().maxCoeff() != 0 ||
      cell_buffer_.size() != static_cast<size_t>(width) * static_cast<size_t>(height)) {
    throw std::invalid_argument(
      "ProjectionLayer sliding storage geometry cannot change after initialization");
  }

  // 判断窗口是否移动
  const Vec3i shift = center_id - local_map_origin_i_;
  result.window_moved = shift.x() != 0 || shift.y() != 0;
  view_rebuild_required_ = result.window_moved;
  result.full_refresh_required = std::abs(shift.x()) >= width_ || std::abs(shift.y()) >= height_;
  slide_dirty_hash_ids_.clear();
  globalIndexToPos(center_id, center_pos);
  SlidingMap::mapSliding(center_pos);   // 调用一次3D滑动，清理旧格子，加入新格子（记录hash_id到slide_dirty_hash_ids_)
  origin_ = origin;

  std::vector<uint8_t> dirty_flags(cell_buffer_.size(), 0U);
  for (const int hash_id : slide_dirty_hash_ids_) {
    if (hash_id < 0 || hash_id >= static_cast<int>(cell_buffer_.size())) {
      continue;
    }
    Vec3i global_id;
    hashIdToGlobalIndex(hash_id, global_id);
    const int x = global_id.x() - local_map_bound_min_i_.x();
    const int y = global_id.y() - local_map_bound_min_i_.y();
    if (x < 0 || y < 0 || x >= width_ || y >= height_) {
      continue;
    }

    // dirty_columns存储需要更新的体素的view_id
    // dirty_flags是为了去重（一个二维体素列会有多个hash值，这些值共用一个二维索引）
    const int view_id = y * width_ + x;
    if (!dirty_flags[static_cast<size_t>(view_id)]) {
      dirty_flags[static_cast<size_t>(view_id)] = 1U;
      result.dirty_columns.push_back(view_id);
    }
  }
  if (result.full_refresh_required && result.dirty_columns.size() != cell_buffer_.size()) {
    result.dirty_columns.resize(cell_buffer_.size());
    for (size_t i = 0; i < result.dirty_columns.size(); ++i) {
      result.dirty_columns[i] = static_cast<int>(i);
    }
  }
  return result;
}

void ProjectionLayer::update(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ColumnScanner & scanner,
  ProjectionUpdateStats * stats)
{
  updateFull(width, height, resolution, origin, now, config, scanner, stats);
}

void ProjectionLayer::updateFull(int width,
  int height,
  double resolution,
  const Eigen::Vector2d & origin,
  double now,
  const ProjectionLayerConfig & config,
  const ColumnScanner & scanner,
  ProjectionUpdateStats * stats)
{
  const auto full_start = std::chrono::steady_clock::now();
  if (width <= 0 || height <= 0 || resolution <= 0.0 || !scanner) {
    width_ = 0;
    height_ = 0;
    resolution_ = 0.0;
    cells_.clear();
    values_.clear();
    mask_.clear();
    if (stats) {
      stats->update_full_time_ms = elapsedMs(full_start);
    }
    return;
  }

  if (!initialized_) {
    const Eigen::Vector2i min_id(static_cast<int>(std::llround(origin.x() / resolution)),
      static_cast<int>(std::llround(origin.y() / resolution)));
    syncSlidingWindow(width, height, resolution, min_id, origin, config);
  }
  // 判断各元素合法性
  if (!matchesGeometry(width, height, resolution, origin)) {
    throw std::invalid_argument("ProjectionLayer::updateFull called with unsynchronized geometry");
  }
  
  current_config_ = config;

    // 地形分析未开启时保持旧逻辑
    if (!config.terrain.enable){
        for (int y = 0; y < height_; ++y){
            for (int x = 0; x < width_; ++x){
                updateOneCell(x, y, now, config, scanner);
            }
        }
    }else{
        // 收集全部体素柱观测
        for (int y = 0; y < height_; ++y){
            for (int x = 0; x < width_; ++x){
                updateColumnObservation(x, y, now, config, scanner);
            }
        }
    }

    // 更新整个Terrain的缓存，重建地形图
    rebuildTerrainFromCache(now, config);
    // 地面连通性
    updateTerrainConnectivity();
    // 提交融合后的分类
    for (int y = 0; y < height_; ++y){
        for (int x = 0; x < width_; ++x){
            commitFusedCell( x, y, now, config);
        }
    }
    // 二维 Mask 后处理
    const auto filter_start = std::chrono::steady_clock::now();
    double view_time_ms = 0.0;
    filterMask(config, nullptr, &view_time_ms);
    view_rebuild_required_ = false;

    if (stats){
        stats->mask_filter_time_ms +=std::max(0.0, elapsedMs(filter_start) - view_time_ms);
        stats->value_mask_time_ms += view_time_ms;
        stats->update_full_time_ms +=elapsedMs(full_start);
        collectClassificationStats(cells_, stats);
    }
}

void ProjectionLayer::updateDirty(
    int width,
    int height,
    double resolution,
    const Eigen::Vector2d& origin,
    double now,
    const ProjectionLayerConfig& config,
    const ColumnScanner& scanner,
    const std::vector<int>& dirty_columns,
    bool force_full_refresh,
    ProjectionUpdateStats* stats)
{
    const auto dirty_start = std::chrono::steady_clock::now();
    const bool geometry_changed =!matchesGeometry(width, height, resolution, origin);
    if (force_full_refresh || geometry_changed || cells_.empty()){
        updateFull( width,height,resolution, origin, now, config, scanner,stats);

        return;
    }

    current_config_ = config;
    const int expected = width_ * height_;
    std::vector<int> dirty;
    dirty.reserve( dirty_columns.size());
    for (int id : dirty_columns){
        if (id >= 0 && id < expected) {
            dirty.push_back(id);
        }
    }

    std::sort( dirty.begin(), dirty.end());
    dirty.erase(std::unique(dirty.begin(), dirty.end()), dirty.end());
    if (!config.terrain.enable){
        for (int id : dirty){
            updateOneCell(id % width_, id / width_, now, config, scanner);
        }
    }else{
        // 只扫描发生变化的三维体素柱
        for (int id : dirty){
            updateColumnObservation( id % width_, id / width_, now, config, scanner);
        }

        // 通过滑动缓存维护地面观测
        // 即使 dirty 为空，也检查时间失效
        rebuildTerrainFromCache(now, config);

        // 地面连通性全局重算
        updateTerrainConnectivity();

        // 统一提交地形融合结果
        for (int y = 0; y < height_; ++y){
            for (int x = 0; x < width_; ++x){
                commitFusedCell(x, y, now, config);
            }
        }
    }

    const auto filter_start = std::chrono::steady_clock::now();
    double view_time_ms = 0.0;

    // 地形连通性变化可能影响远处栅格
    const bool global_filter = config.terrain.enable || view_rebuild_required_;

    filterMask(config, global_filter ? nullptr : &dirty, &view_time_ms);
    view_rebuild_required_ = false;

    if (stats){
        stats->mask_filter_time_ms += std::max(0.0, elapsedMs(filter_start) - view_time_ms);
        stats->value_mask_time_ms += view_time_ms;
        stats->update_dirty_time_ms += elapsedMs(dirty_start);
        collectClassificationStats(cells_, stats);
    }
}

bool ProjectionLayer::matchesGeometry(
  int width, int height, double resolution, const Eigen::Vector2d & origin) const
{
  return width_ == width && height_ == height &&
         cells_.size() == static_cast<size_t>(width) * static_cast<size_t>(height) &&
         std::abs(resolution_ - resolution) <= 1.0e-9 && (origin_ - origin).norm() <= 1.0e-9;
}

void ProjectionLayer::applyValueAndMask(CellData & cell, const ProjectionLayerConfig & config)
{
  // value is a cost/debug layer; mask is the 2D ESDF source, where 0 is obstacle and 1 is free.
  switch (cell.type) {
  case CellType::UNKNOWN:
    cell.value = config.unknown_as_occupied ? 254U : 255U;
    cell.mask = config.unknown_as_occupied ? 0U : 1U;
    cell.traversable = config.unknown_as_occupied ? 0U : 1U;
    break;
  case CellType::FREE:
    cell.value = 0U;
    cell.mask = 1U;
    cell.traversable = 1U;
    break;
  case CellType::PASSABLE:
    cell.value = config.passable_as_free ? 0U : config.passable_cost;
    cell.mask = 1U;
    cell.traversable = 1U;
    break;
  case CellType::OCCUPIED:
    cell.value = 254U;
    cell.mask = 0U;
    cell.traversable = 0U;
    break;
  }
}

void ProjectionLayer::collectClassificationStats(
  const std::vector<CellData> & cells, ProjectionUpdateStats * stats)
{
  if (!stats) {
    return;
  }
  stats->thin_surface_count = 0.0;
  stats->vertical_wall_count = 0.0;
  stats->hollow_tunnel_count = 0.0;
  stats->ambiguous_occupied_count = 0.0;
  stats->empty_column_count = 0.0;
  stats->insufficient_observation_count = 0.0;
  for (const auto & cell : cells) {
    switch (cell.raw_reason) {
    case ProjectionClassReason::INSUFFICIENT_OBSERVATION:
      stats->insufficient_observation_count += 1.0;
      break;
    case ProjectionClassReason::EMPTY_COLUMN:
      stats->empty_column_count += 1.0;
      break;
    case ProjectionClassReason::THIN_SURFACE:
      stats->thin_surface_count += 1.0;
      break;
    case ProjectionClassReason::SOLID_VERTICAL_WALL:
      stats->vertical_wall_count += 1.0;
      break;
    case ProjectionClassReason::HOLLOW_TUNNEL:
      stats->hollow_tunnel_count += 1.0;
      break;
    case ProjectionClassReason::AMBIGUOUS_OCCUPIED:
      stats->ambiguous_occupied_count += 1.0;
      break;
    }
  }
}

//把cell的原始分类和上一帧的状态结合起来决定这一帧的最终base_type
void ProjectionLayer::updateOneCell(
  int x, int y, double now, const ProjectionLayerConfig & config, const ColumnScanner & scanner)
{
  // 
  const ColumnStats stats = scanner(x, y);
  const int hash_id = hashIndexFromLocal(x, y);
  const CellData previous = cell_buffer_[static_cast<size_t>(hash_id)];

  CellData cell;
  cell.last_hit_time = static_cast<float>(stats.last_hit_time);
  cell.last_update_time = static_cast<float>(stats.last_update_time);
  const CellType raw_type = classifyCell(stats, cell, config, resolution_);
  cell.raw_type = raw_type;
  cell.base_type = previous.base_type;    // 上一帧的类型
  cell.pending_type = previous.pending_type;   // hysteresis中等待确认的目标类型
  cell.pending_count = previous.pending_count;
  cell.occupied_clear_deadline = previous.occupied_clear_deadline;

  // 判断上一帧是否处于"障碍保持状态"
  const bool hold_active = previous.occupied_clear_deadline > 0.0;
  // 本帧如果判为OCCUPIED
  if (raw_type == CellType::OCCUPIED) {
    cell.base_type = CellType::OCCUPIED;
    cell.occupied_clear_deadline = 0.0;
    cell.pending_type = CellType::OCCUPIED;
    cell.pending_count = 0U;
  } 
  // 开启了hold且（上一帧OCCUPIED或hold还在生效）
  else if (config.obstacle_hold_time > 0.0 &&
             (previous.raw_type == CellType::OCCUPIED || hold_active)) {
    if (!hold_active) {
      cell.occupied_clear_deadline = now + config.obstacle_hold_time;
    }
    if (now < cell.occupied_clear_deadline) {
      cell.base_type = CellType::OCCUPIED;
      cell.pending_type = raw_type;
      cell.pending_count = 0U;
    } else {
      cell.base_type = raw_type;
      cell.occupied_clear_deadline = 0.0;
      cell.pending_type = raw_type;
      cell.pending_count = 0U;
    }
  } else {
    cell.occupied_clear_deadline = 0.0;
    cell.base_type = applyHysteresis(cell, raw_type, config);
  }
  cell.type = cell.base_type;
  cell.hole_filled = false;
  cell_buffer_[static_cast<size_t>(hash_id)] = cell;
}

// 找出状态发生变化的栅格
bool ProjectionLayer::advanceObstacleClearance(
  double now, const ProjectionLayerConfig & config)
{
  if(config.terrain.enable){
    return false;
  }

  std::vector<int> changed_indices;
  for (size_t hash_id = 0; hash_id < cell_buffer_.size(); ++hash_id) {
    auto & cell = cell_buffer_[hash_id];
    if (cell.occupied_clear_deadline <= 0.0 || now < cell.occupied_clear_deadline) {
      continue;
    }
    cell.occupied_clear_deadline = 0.0;
    if (cell.raw_type == CellType::OCCUPIED || cell.base_type != CellType::OCCUPIED) {
      continue;
    }
    cell.base_type = cell.raw_type;
    cell.pending_type = cell.raw_type;
    cell.pending_count = 0U;
    Vec3i global_id;
    hashIdToGlobalIndex(static_cast<int>(hash_id), global_id);
    const int x = global_id.x() - local_map_bound_min_i_.x();
    const int y = global_id.y() - local_map_bound_min_i_.y();
    if (x >= 0 && y >= 0 && x < width_ && y < height_) {
      changed_indices.push_back(y * width_ + x);
    }
  }
  if (!changed_indices.empty()) {
    filterMask(config, &changed_indices);
  }
  return !changed_indices.empty();
}

/*
上一次确认的base_type是OCCUPIED但本帧不是，
需要经过config.hysteresis_count次确认才能清除Occupied
*/
CellType ProjectionLayer::applyHysteresis(
  CellData & cell, CellType raw_type, const ProjectionLayerConfig & config)
{
  // OCCUPIED enters immediately; clearing to FREE/PASSABLE waits for repeated confirmation.
  if (!config.hysteresis_en || config.hysteresis_count <= 0 ||
      cell.base_type == CellType::UNKNOWN ||
      raw_type == CellType::OCCUPIED) {
    cell.base_type = raw_type;
    cell.pending_type = raw_type;
    cell.pending_count = 0U;
    return cell.base_type;
  }

  if (raw_type == cell.base_type) {
    cell.pending_type = raw_type;
    cell.pending_count = 0U;
    return cell.base_type;
  }

  if (cell.base_type == CellType::OCCUPIED && raw_type != CellType::OCCUPIED) {
    if (cell.pending_type != raw_type) {
      cell.pending_type = raw_type;
      cell.pending_count = 1U;
    } else {
      cell.pending_count = static_cast<uint8_t>(std::min<int>(255, cell.pending_count + 1));
    }
    if (cell.pending_count >= static_cast<uint8_t>(config.hysteresis_count)) {
      cell.base_type = raw_type;
      cell.pending_count = 0U;
    }
    return cell.base_type;
  }

  cell.base_type = raw_type;
  cell.pending_type = raw_type;
  cell.pending_count = 0U;
  return cell.base_type;
}

void ProjectionLayer::filterMask(
  const ProjectionLayerConfig & config,
  const std::vector<int> * base_dirty_indices,
  double * view_time_ms)
{
  if (width_ <= 0 || height_ <= 0 || cell_buffer_.empty()) {
    return;
  }

  std::vector<int> affected;
  if (base_dirty_indices) {
    constexpr int kFilterInfluenceRadius = 2;
    const size_t expected = static_cast<size_t>(width_) * static_cast<size_t>(height_);
    std::vector<uint8_t> update_mask(expected, 0U);
    affected.reserve(base_dirty_indices->size() * 25U);
    for (const int view_id : *base_dirty_indices) {
      if (view_id < 0 || view_id >= static_cast<int>(expected)) {
        continue;
      }
      const int cx = view_id % width_;
      const int cy = view_id / width_;
      for (int dy = -kFilterInfluenceRadius; dy <= kFilterInfluenceRadius; ++dy) {
        for (int dx = -kFilterInfluenceRadius; dx <= kFilterInfluenceRadius; ++dx) {
          const int nx = cx + dx;
          const int ny = cy + dy;
          if (nx < 0 || ny < 0 || nx >= width_ || ny >= height_) {
            continue;
          }
          const int nidx = ny * width_ + nx;
          if (update_mask[static_cast<size_t>(nidx)] == 0U) {
            update_mask[static_cast<size_t>(nidx)] = 1U;
            affected.push_back(nidx);
          }
        }
      }
    }
  } else {
    const int expected = width_ * height_;
    affected.resize(static_cast<size_t>(expected));
    for (int i = 0; i < expected; ++i) {
      affected[static_cast<size_t>(i)] = i;
    }
  }

  if (config.mask_filter_en) {
    fillMask(config, affected);
    denoiseMask(config, affected);
  } else {
    for (const int view_id : affected) {
      const int x = view_id % width_;
      const int y = view_id / width_;
      CellData & cell =
        cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
      cell.hole_filled = false;
      cell.type = cell.base_type;
    }
  }

  const auto view_start = std::chrono::steady_clock::now();
  if (base_dirty_indices) {
    for (const int view_id : affected) {
      updateView(view_id, config);
    }
  } else {
    rebuildViews(config);
  }
  if (view_time_ms) {
    *view_time_ms += elapsedMs(view_start);
  }
}

void ProjectionLayer::fillMask(
  const ProjectionLayerConfig & config, const std::vector<int> & candidate_indices)
{
  for (const int view_id : candidate_indices) {
    const int x = view_id % width_;
    const int y = view_id / width_;
    CellData & cell = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
    cell.hole_filled = false;
    if (x <= 0 || y <= 0 || x >= width_ - 1 || y >= height_ - 1 ||
        (cell.base_type != CellType::UNKNOWN && cell.base_type != CellType::FREE)) {
      continue;
    }

    int occupied_neighbors = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const CellData & neighbor = cell_buffer_[static_cast<size_t>(
          hashIndexFromLocal(x + dx, y + dy))];
        if (neighbor.base_type == CellType::OCCUPIED) {
          ++occupied_neighbors;
        }
      }
    }
    cell.hole_filled = occupied_neighbors >= config.fill_occ_min;
  }
}

void ProjectionLayer::denoiseMask(
  const ProjectionLayerConfig & config, const std::vector<int> & candidate_indices)
{
  for (const int view_id : candidate_indices) {
    const int x = view_id % width_;
    const int y = view_id / width_;
    CellData & cell = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
    const CellType filled_type =  cell.hole_filled ? CellType::OCCUPIED : cell.base_type;
    cell.type = filled_type;
    if (config.terrain.enable){
      // 地形模式下不允许去噪删除
      // 已确认障碍和仍在保持期的障碍
      if (cell.terrain_hard_block ||
          cell.base_type == CellType::OCCUPIED){
          cell.type = CellType::OCCUPIED;
          continue;
      }
  }

    if (filled_type != CellType::OCCUPIED ||
        x <= 0 || y <= 0 || x >= width_ - 1 || y >= height_ - 1) {
      continue;
    }

    int occupied_neighbors = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) {
          continue;
        }
        const CellData & neighbor = cell_buffer_[static_cast<size_t>(  hashIndexFromLocal(x + dx, y + dy))];
        if (neighbor.base_type == CellType::OCCUPIED || neighbor.hole_filled) {
          ++occupied_neighbors;
        }
      }
    }
    if (occupied_neighbors <= config.denoise_occ_max) {
      cell.type = CellType::UNKNOWN;
    }
  }
}

void ProjectionLayer::updateView(int view_id, const ProjectionLayerConfig & config)
{
  const int x = view_id % width_;
  const int y = view_id / width_;
  const size_t view_index = static_cast<size_t>(view_id);
  CellData & stored = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
  applyValueAndMask(stored, config);
  cells_[view_index] = stored;
  values_[view_index] = stored.value;
  mask_[view_index] = stored.mask;
}

void ProjectionLayer::rebuildViews(const ProjectionLayerConfig & config)
{
  const size_t expected = static_cast<size_t>(std::max(0, width_)) * static_cast<size_t>(std::max(0, height_));
  cells_.resize(expected);
  values_.resize(expected);
  mask_.resize(expected);
  for (int y = 0; y < height_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const size_t view_id = static_cast<size_t>(y) * static_cast<size_t>(width_) + static_cast<size_t>(x);
      updateView(static_cast<int>(view_id), config);
    }
  }
}

int ProjectionLayer::hashIndexFromLocal(int x, int y) const
{
  const Vec3i global_id(local_map_bound_min_i_.x() + x, local_map_bound_min_i_.y() + y, 0);
  return SlidingMap::getHashIndexFromGlobalIndex(global_id);
}

void ProjectionLayer::resetLocalMap()
{
  slide_dirty_hash_ids_.clear();
  for (size_t i = 0; i < cell_buffer_.size(); ++i) {
    CellData cell;
    applyValueAndMask(cell, current_config_);
    cell_buffer_[i] = cell;
    slide_dirty_hash_ids_.push_back(static_cast<int>(i));
  }
}

void ProjectionLayer::resetCell(const int & hash_id)
{
  if (hash_id < 0 || hash_id >= static_cast<int>(cell_buffer_.size())) {
    return;
  }
  CellData cell;
  applyValueAndMask(cell, current_config_);
  cell_buffer_[static_cast<size_t>(hash_id)] = cell;
  slide_dirty_hash_ids_.push_back(hash_id);
}

CellType ProjectionLayer::fuseTerrainClassification(CellData& cell, const TerrainCell& terrain, const ProjectionLayerConfig& config) {
    const CellType original = cell.raw_type;
    if (!config.terrain.enable) { return original; }
    cell.terrain_type = terrain.type;
    cell.terrain_hard_block = terrain.hard_block;
    cell.terrain_connected = terrain.connected;
    cell.terrain_safe_to_clear = terrain.safe_to_clear;
    cell.terrain_slope_deg = terrain.slope_deg;
    cell.terrain_plane_rms = terrain.plane_rms;
    cell.terrain_step_height = terrain.step_height;
    // 1. 原算法确认的实心墙永远保留
    if (cell.raw_reason == ProjectionClassReason::SOLID_VERTICAL_WALL) {
        cell.terrain_hard_block = true;
        return CellType::OCCUPIED;
    }
    // 2. 硬障碍物与危险地形
    if (cell.ground.hard_obstacle || terrain.hard_block || terrain.type == TerrainType::STEEP_SLOPE || terrain.type == TerrainType::STEP || terrain.type == TerrainType::OVERHANG || terrain.type == TerrainType::ROUGH || terrain.type == TerrainType::UNSUPPORTED) {
        cell.terrain_hard_block = true;
        return CellType::OCCUPIED;
    }
    // 3. 原始观测不足
    if (original == CellType::UNKNOWN) { return CellType::UNKNOWN; }
    // 4. 地面是否可信、连续和安全
    const bool safe_surface = terrain.valid && terrain.connected && terrain.safe_to_clear && cell.ground.clearance_known && terrain.confidence >= config.terrain.clear_confidence && (terrain.type == TerrainType::FLAT || terrain.type == TerrainType::WALKABLE_SLOPE);
    if (!safe_surface) {
        // 有占据但无法证明是安全地面
        if (original == CellType::OCCUPIED || original == CellType::PASSABLE) { return CellType::OCCUPIED; }
        // 没有占据不代表一定具有地面支撑
        return CellType::UNKNOWN;
    }
    // 5. 原始 OCCUPIED 恢复
    if (original == CellType::OCCUPIED) {
        if (!config.terrain.allow_occupied_recovery) { return CellType::OCCUPIED; }
        if (cell.raw_reason != ProjectionClassReason::AMBIGUOUS_OCCUPIED) { return CellType::OCCUPIED; }
        if (cell.terrain_clear_count < config.terrain.clear_confirm_count) { return CellType::OCCUPIED; }
        return CellType::PASSABLE;
    }
    // 6. 已经证实安全的地面
    return CellType::PASSABLE;
}

void ProjectionLayer::updateColumnObservation(int x, int y, double now, const ProjectionLayerConfig& config, const ColumnScanner& scanner) {
    const int hash_id = hashIndexFromLocal(x, y);
    CellData& cell = cell_buffer_[static_cast<size_t>(hash_id)];
    const ColumnStats stats = scanner(x, y);
    // 保留已有 base_type、pending_count、obstacle_clear_deadline 等历史状态
    cell.last_hit_time = stats.last_hit_time;
    cell.last_update_time = stats.last_update_time;
    cell.latest_column_evidence_time = stats.last_update_time;
    // 防止旧分类的高度统计残留
    cell.height_delta = 0.0F;
    cell.vertical_occupancy_ratio = 0.0F;
    cell.occupied_z_min_abs = std::numeric_limits<float>::quiet_NaN();
    cell.occupied_z_max_abs = std::numeric_limits<float>::quiet_NaN();
    cell.raw_type = classifyCell(stats, cell, config, resolution_);
    // 只缓存地面候选，不长期缓存整列体素
    cell.ground = stats.ground;
}

void ProjectionLayer::rebuildTerrainFromCache(double now, const ProjectionLayerConfig& config) {
    terrain_layer_.reset(width_, height_, resolution_);
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            const int hash_id = hashIndexFromLocal(x, y);
            const CellData& cell = cell_buffer_[static_cast<size_t>(hash_id)];
            terrain_layer_.setGround(x, y, cell.ground);
        }
    }
    terrain_layer_.updateFull(now, config.terrain);
}

void ProjectionLayer::setRobotGroundSeed(const Eigen::Vector2d& position, double expected_ground_height) {
    robot_seed_xy_ = position;
    robot_seed_height_ = expected_ground_height;
    robot_seed_valid_ = position.allFinite() && std::isfinite(expected_ground_height);
}

void ProjectionLayer::updateTerrainConnectivity() {
    const TerrainConfig& cfg = current_config_.terrain;
    if (!cfg.enable) { return; }
    constexpr double PI = 3.14159265358979323846;
    const double max_slope_rad = cfg.max_slope_deg * PI / 180.0;
    auto inside = [this](int x, int y) { return x >= 0 && x < width_ && y >= 0 && y < height_; };
    auto isCandidate = [this, &cfg](int x, int y) {
        const TerrainCell& t = terrain_layer_.get(x, y);
        const GroundCell& g = terrain_layer_.getGround(x, y);
        const CellData& cell = cell_buffer_[static_cast<size_t>(hashIndexFromLocal(x, y))];
        const bool safe_type = t.type == TerrainType::FLAT || t.type == TerrainType::WALKABLE_SLOPE;
        const bool solid_wall = cell.raw_reason == ProjectionClassReason::SOLID_VERTICAL_WALL;
        return t.valid && safe_type && !solid_wall && !t.hard_block && !g.hard_obstacle && g.clearance_known && t.confidence >= cfg.clear_confidence;
    };
    // 1. 清空旧连通状态
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            auto& t = terrain_layer_.mutableTerrain(x, y);
            t.connected = false;
            t.safe_to_clear = false;
        }
    }
    if (!robot_seed_valid_) { return; }
    // 2. 机器人世界坐标转为当前视图索引
    const int rx = static_cast<int>(std::floor((robot_seed_xy_.x() - origin_.x()) / resolution_));
    const int ry = static_cast<int>(std::floor((robot_seed_xy_.y() - origin_.y()) / resolution_));
    if (!inside(rx, ry)) { return; }
    const int search_radius = static_cast<int>(std::ceil(cfg.seed_search_radius / resolution_));
    int seed_x = -1;
    int seed_y = -1;
    double best_distance = std::numeric_limits<double>::infinity();
    // 3. 寻找可信的机器人接地点附近种子
    for (int dy = -search_radius; dy <= search_radius; ++dy) {
        for (int dx = -search_radius; dx <= search_radius; ++dx) {
            const int x = rx + dx;
            const int y = ry + dy;
            if (!inside(x, y) || !isCandidate(x, y)) { continue; }
            const double world_x = origin_.x() + (x + 0.5) * resolution_;
            const double world_y = origin_.y() + (y + 0.5) * resolution_;
            const double distance = std::hypot(world_x - robot_seed_xy_.x(), world_y - robot_seed_xy_.y());
            if (distance > cfg.seed_search_radius) { continue; }
            // 第一版要求种子所在机器人栅格本身具有地面证据，避免跨未知区域选种子
            if (x != rx || y != ry) { continue; }
            const auto& t = terrain_layer_.get(x, y);
            if (std::abs(t.ground_height - robot_seed_height_) > cfg.seed_height_tolerance) { continue; }
            if (distance < best_distance) { best_distance = distance; seed_x = x; seed_y = y; }
        }
    }
    if (seed_x < 0 || seed_y < 0) { return; }
    // 4. 四邻域 BFS
    std::queue<int> queue;
    auto& seed = terrain_layer_.mutableTerrain(seed_x, seed_y);
    seed.connected = true;
    seed.safe_to_clear = true;
    queue.push(seed_y * width_ + seed_x);
    constexpr int DX[4] = {1, -1, 0, 0};
    constexpr int DY[4] = {0, 0, 1, -1};
    while (!queue.empty()) {
        const int id = queue.front();
        queue.pop();
        const int x = id % width_;
        const int y = id / width_;
        const auto& current = terrain_layer_.get(x, y);
        for (int k = 0; k < 4; ++k) {
            const int nx = x + DX[k];
            const int ny = y + DY[k];
            if (!inside(nx, ny) || !isCandidate(nx, ny)) { continue; }
            auto& next = terrain_layer_.mutableTerrain(nx, ny);
            if (next.connected) { continue; }
            const double dh = next.ground_height - current.ground_height;
            const double max_dh = resolution_ * std::tan(max_slope_rad) + cfg.max_step_height;
            if (std::abs(dh) > max_dh) { continue; }
            // 利用两端法向量预测坡面高度变化
            const double a1 = -current.normal.x() / current.normal.z();
            const double b1 = -current.normal.y() / current.normal.z();
            const double a2 = -next.normal.x() / next.normal.z();
            const double b2 = -next.normal.y() / next.normal.z();
            const double dx = DX[k] * resolution_;
            const double dy = DY[k] * resolution_;
            const double pred1 = a1 * dx + b1 * dy;
            const double pred2 = a2 * dx + b2 * dy;
            const double edge_residual = std::max(std::abs(dh - pred1), std::abs(dh - pred2));
            if (edge_residual > cfg.max_step_height) { continue; }
            next.connected = true;
            next.safe_to_clear = true;
            queue.push(ny * width_ + nx);
        }
    }
}

void ProjectionLayer::commitFusedCell(int x, int y, double now, const ProjectionLayerConfig& config) {
    const int hash_id = hashIndexFromLocal(x, y);
    CellData& cell = cell_buffer_[static_cast<size_t>(hash_id)];
    const CellType previous_fused = cell.fused_type;
    CellType fused = cell.raw_type;
    // 1. 地形融合
    if (config.terrain.enable) {
        const TerrainCell& terrain = terrain_layer_.get(x, y);
        const bool can_confirm = config.terrain.allow_occupied_recovery && terrain.valid && terrain.connected && terrain.safe_to_clear && !terrain.hard_block && !cell.ground.hard_obstacle && cell.ground.clearance_known && terrain.confidence >= config.terrain.clear_confidence && cell.raw_reason == ProjectionClassReason::AMBIGUOUS_OCCUPIED && (terrain.type == TerrainType::FLAT || terrain.type == TerrainType::WALKABLE_SLOPE);
        if (!can_confirm) {
            cell.terrain_clear_count = 0;
        } else {
            // 只使用新的地面命中证据累加
            const double evidence_time = cell.ground.last_hit_time;
            if (evidence_time > cell.last_terrain_confirm_time) {
                cell.terrain_clear_count = std::min(cell.terrain_clear_count + 1, std::max(1, config.terrain.clear_confirm_count));
                cell.last_terrain_confirm_time = evidence_time;
            }
        }
        fused = fuseTerrainClassification(cell, terrain, config);
    } else {
        cell.terrain_hard_block = false;
        cell.terrain_safe_to_clear = false;
        cell.terrain_connected = false;
        cell.terrain_clear_count = 0;
    }
    cell.fused_type = fused;
    // 2. 新出现的障碍立即生效
    if (fused == CellType::OCCUPIED) {
        cell.base_type = CellType::OCCUPIED;
        cell.pending_type = CellType::OCCUPIED;
        cell.pending_count = 0U;
        cell.occupied_clear_deadline = 0.0;
    }
    // 3. 证据不足时不能清除旧障碍
    else if (fused == CellType::UNKNOWN && cell.base_type == CellType::OCCUPIED) {
        cell.occupied_clear_deadline = 0.0;
        cell.pending_type = CellType::OCCUPIED;
        cell.pending_count = 0U;
    }
    // 4. 保留原有障碍物时间保持机制
    else if (config.obstacle_hold_time > 0.0 && (previous_fused == CellType::OCCUPIED || cell.occupied_clear_deadline > 0.0)) {
        if (cell.occupied_clear_deadline <= 0.0) {
            cell.occupied_clear_deadline = now + config.obstacle_hold_time;
        }
        if (now < cell.occupied_clear_deadline) {
            cell.base_type = CellType::OCCUPIED;
            cell.pending_type = fused;
            cell.pending_count = 0U;
        } else {
            cell.occupied_clear_deadline = 0.0;
            // 地形恢复已完成独立多次观测确认
            if (config.terrain.enable && cell.terrain_safe_to_clear) {
                cell.base_type = fused;
                cell.pending_type = fused;
                cell.pending_count = 0U;
            } else {
                cell.base_type = applyHysteresis(cell, fused, config);
            }
        }
    }
    // 5. 对安全地形使用已完成的确认结果
    else if (config.terrain.enable && cell.terrain_safe_to_clear && fused == CellType::PASSABLE) {
        cell.base_type = fused;
        cell.pending_type = fused;
        cell.pending_count = 0U;
        cell.occupied_clear_deadline = 0.0;
    }
    // 6. 原有迟滞逻辑
    else {
        cell.base_type = applyHysteresis(cell, fused, config);
        cell.occupied_clear_deadline = 0.0;
    }
    // 7. 提交给后续二维 Mask 滤波
    cell.type = cell.base_type;
    cell.hole_filled = false;
}

}  // namespace rog_map