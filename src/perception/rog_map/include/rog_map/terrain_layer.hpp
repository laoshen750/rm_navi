#pragma once

#include <Eigen/Core>
#include <cstdint>
#include <vector>
#include <limits>

namespace rog_map {

enum class TerrainType : uint8_t {
    UNKNOWN = 0,
    FLAT,
    WALKABLE_SLOPE,
    STEEP_SLOPE,
    STEP,
    ROUGH,
    UNSUPPORTED,
    OVERHANG
};

struct TerrainConfig
{
    bool enable = true;

    // 局部平面拟合
    int window_radius = 2;
    int min_neighbors = 9;

    // 坡度约束，单位：度
    double flat_slope_deg = 5.0;
    double max_slope_deg = 25.0;

    // 地形几何约束，单位：米
    double max_plane_rms = 0.06;
    double max_step_height = 0.10;

    // 地面候选连续占据段最大厚度
    double max_ground_thickness = 0.20;

    // 机器人净空
    double robot_height = 0.60;
    double clearance_margin = 0.10;
    double ground_tolerance = 0.02;

    // 净空区域已知自由体素比例
    double min_clearance_ratio = 1.0;

    // 时间有效性
    double max_evidence_age = 3.0;
    double evidence_decay_tau = 2.0;

    // 机器人接地点估计的搜索范围
    double seed_search_radius = 0.30;
    double seed_height_tolerance = 0.15;

    // 机器人位姿参考点距地面高度
    double pose_to_ground_height = 0.40;

    // 障碍恢复
    bool allow_occupied_recovery = true;

    double clear_confidence = 0.60;
    int clear_confirm_count = 3;
};

struct GroundCell {
    // 地面证据是否有效
    bool valid = false;
    bool clearance_valid = false;
    // 地面上是否有硬障碍
    bool hard_obstacle = false;
    double height = std::numeric_limits<double>::quiet_NaN();
    // 地面证据置信度
    double confidence = 0.0;
    // 地面最近命中时间
    double last_hit_time = 0.0;
    uint64_t observation_sequence = 0;
    bool clearance_known = false;
    double clearance_ratio = 0.0;
};

struct TerrainCell {
    TerrainType type = TerrainType::UNKNOWN;

    bool valid = false;
    bool connected = false;
    bool hard_block = false;
    bool safe_to_clear = false;

    double ground_height = 0.0;
    double slope_deg = 0.0;
    double step_height = 0.0;
    double confidence = 0.0;

    Eigen::Vector3d normal =
        Eigen::Vector3d::UnitZ();
};

class TerrainLayer {
public:
    void reset(
        int width,
        int height,
        double resolution);

    void setGround(
        int x, int y,
        const GroundCell& ground);

    const GroundCell& getGround(int x, int y) const;

    const TerrainCell& get(
        int x, int y) const;

    void updateFull(
        double now,
        const TerrainConfig& config);

    void updateDirty(
        const std::vector<int>& dirty_ids,
        double now,
        const TerrainConfig& config);

    TerrainCell& multiTerrain(int x, int y);

private:
    int width_ = 0;
    int height_ = 0;
    double resolution_ = 0.0;

    std::vector<GroundCell> ground_;
    std::vector<TerrainCell> terrain_;

    bool inside(int x, int y) const;

    int index(int x, int y) const;

    void estimateOneCell(
        int x, int y,
        double now,
        const TerrainConfig& config);
};

} // namespace rog_map
