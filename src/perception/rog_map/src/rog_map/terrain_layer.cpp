#include <rog_map/terrain_layer.hpp>

#include <Eigen/QR>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace rog_map {
namespace {
bool validGround(const GroundCell& g, double now, const TerrainConfig& cfg){
    if (!g.valid ||
        !std::isfinite(g.height) ||
        !std::isfinite(g.confidence) ||
        !std::isfinite(g.last_hit_time) ||
        g.confidence <= 0.0 ||
        g.last_hit_time <= 0.0){
        return false;
    }

    const double age =now - g.last_hit_time;

    return std::isfinite(age) && age >= 0.0 && age <= cfg.max_evidence_age;
}
}

// 地面高度地图管理
void TerrainLayer::reset(int width, int height, double resolution)
{
    if (width <= 0 ||
        height <= 0 ||
        resolution <= 0.0) {
        throw std::invalid_argument(
            "Invalid terrain geometry");
    }

    width_ = width;
    height_ = height;
    resolution_ = resolution;

    ground_.assign(
        static_cast<size_t>(width) * height,
        GroundCell{});

    terrain_.assign(
        ground_.size(),
        TerrainCell{});
}

bool TerrainLayer::inside(int x, int y) const
{
    return x >= 0 && x < width_ &&
           y >= 0 && y < height_;
}

int TerrainLayer::index(int x, int y) const
{
    return y * width_ + x;
}

void TerrainLayer::setGround(
    int x, int y,
    const GroundCell& ground)
{
    if (!inside(x, y))
        return;

    ground_[index(x, y)] = ground;
}

const TerrainCell& TerrainLayer::get(
    int x, int y) const
{
    return terrain_.at(index(x, y));
}

// GroundCell查询接口
const GroundCell& TerrainLayer::getGround(int x, int y) const
{
    if (!inside(x, y)) {
        throw std::out_of_range(
            "Ground cell out of range");
    }

    return ground_.at(index(x, y));
}

// TerrainCell查询接口
TerrainCell& TerrainLayer::mutableTerrain(int x, int y)
{
    if (!inside(x, y)) {
        throw std::out_of_range(
            "Terrain cell out of range");
    }

    return terrain_.at(index(x, y));
}

// 局部平面拟合（加权最小二乘）
void TerrainLayer::estimateOneCell(int x, int y, double now, const TerrainConfig& cfg){
    TerrainCell result;
    const int id = index(x, y);
    const GroundCell& center = ground_[id];

    // 查看地面上是否有硬障碍物
    if (center.hard_obstacle){
        result.type = TerrainType::OVERHANG;
        result.hard_block = true;
        terrain_[id] = result;
        return;
    }

    // 检查中心地面证据
    if (!validGround(center, now, cfg)){
        terrain_[id] = result;
        return;
    }

    result.ground_height = center.height;
    const int radius = std::max(1, cfg.window_radius);

    std::vector<Eigen::Vector3d> samples;
    std::vector<double> weights;

    // +1保证有中心格
    const int window_size = (2 * radius + 1) * (2 * radius + 1);
    samples.reserve(window_size);
    weights.reserve(window_size);

    // 收集局部地面邻域
    for (int dy = -radius; dy <= radius; ++dy){
        for (int dx = -radius; dx <= radius; ++dx)
        {
            const int nx = x + dx;
            const int ny = y + dy;

            if (!inside(nx, ny)) {
                continue;
            }

            const GroundCell& g = ground_[index(nx, ny)];

            if (!validGround(g, now, cfg) || g.hard_obstacle){
                continue;
            }

            // 权重随时间衰减
            const double age = now - g.last_hit_time;
            const double time_weight = std::exp(-age / std::max(1e-6, cfg.evidence_decay_tau));
            const double weight =std::clamp(g.confidence, 0.0, 1.0) * time_weight / (1.0 + dx * dx + dy * dy);

            if (!std::isfinite(weight) || weight <= 1e-9){
                continue;
            }

            samples.emplace_back(
                dx * resolution_,
                dy * resolution_,
                g.height - center.height);

            weights.push_back(weight);
        }
    }

    const int n = static_cast<int>(samples.size());

    if (n < std::max(3, cfg.min_neighbors))
    {
        terrain_[id] = result;
        return;
    }

    // 构建加权最小二乘矩阵
    Eigen::MatrixXd A(n, 3);
    Eigen::VectorXd B(n);

    for (int i = 0; i < n; ++i){
        const double sw = std::sqrt(weights[i]);

        A(i, 0) = samples[i].x() * sw;
        A(i, 1) = samples[i].y() * sw;
        A(i, 2) = sw;

        B(i) = samples[i].z() * sw;
    }

    // QR 分解
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> solver(A);

    if (solver.rank() < 3){
        terrain_[id] = result;
        return;
    }

    const Eigen::Vector3d plane = solver.solve(B);

    if (!plane.allFinite()){
        terrain_[id] = result;
        return;
    }

    const double a = plane.x();
    const double b = plane.y();
    const double c = plane.z();

    constexpr double PI =
        3.14159265358979323846;

    constexpr double RAD_TO_DEG =
        180.0 / PI;

    // 斜面法向量及坡度
    result.normal = Eigen::Vector3d(-a, -b, 1.0) .normalized();
    result.slope_deg = std::atan(std::hypot(a, b)) * RAD_TO_DEG;

    // 中心地面置信度
    const double center_age = now - center.last_hit_time;
    const double age_confidence = std::exp(-center_age / std::max(1e-6, cfg.evidence_decay_tau));
    const double coverage = static_cast<double>(n) / static_cast<double>(window_size);
    result.confidence = std::min(std::clamp(center.confidence, 0.0, 1.0), coverage) * age_confidence;

    // 台阶高度检测
    double max_step = 0.0;
    bool excessive_height_jump = false;
    int valid_adjacent_count = 0;
    const double max_slope_rad = cfg.max_slope_deg * PI / 180.0;
    // 前后左右
    for (int dy = -1; dy <= 1; ++dy){
        for (int dx = -1; dx <= 1; ++dx){
            if (dx == 0 && dy == 0) {
                continue;
            }

            const int nx = x + dx;
            const int ny = y + dy;

            if (!inside(nx, ny)) {
                continue;
            }

            const auto& neighbor = ground_[index(nx, ny)];

            if (!validGround(neighbor, now, cfg) || neighbor.hard_obstacle)
            {
                continue;
            }

            ++valid_adjacent_count;

            const double actual = neighbor.height - center.height;
            const double delta_x = dx * resolution_;
            const double delta_y = dy * resolution_;
            const double predicted = a * delta_x + b * delta_y;
            const double residual = std::abs(actual - predicted);
            // 最大残差
            max_step = std::max(max_step, residual);
            // 中心点到偏移点的距离
            const double distance = std::hypot(delta_x, delta_y);
            // 允许的最大高度跳变
            const double max_height_jump = distance * std::tan(max_slope_rad) + cfg.max_step_height;

            if (std::abs(actual) > max_height_jump){
                excessive_height_jump = true;
            }
        }
    }

    result.step_height = max_step;

    if (!std::isfinite(result.slope_deg) ||
        !std::isfinite(result.plane_rms) ||
        !std::isfinite(result.step_height) ||
        !result.normal.allFinite()){
        terrain_[id] = TerrainCell{};
        return;
    }

    result.valid = true;

    // 地形分类
    if (result.step_height > cfg.max_step_height || excessive_height_jump){
        result.type = TerrainType::STEP;
        result.hard_block = true;
    }else if (result.slope_deg > cfg.max_slope_deg){
        result.type = TerrainType::STEEP_SLOPE;
        result.hard_block = true;
    }else if (valid_adjacent_count < 2){
        result.type = TerrainType::UNSUPPORTED;
        result.hard_block = true;
    }else if (result.slope_deg <= cfg.flat_slope_deg){
        result.type = TerrainType::FLAT;
    }else{
        result.type = TerrainType::WALKABLE_SLOPE;
    }

    // 连通性由 ProjectionLayer 后续计算
    result.connected = false;
    // 必须等净空、连通性确认后才能恢复
    result.safe_to_clear = false;
    terrain_[id] = result;
}

void TerrainLayer::updateFull(double now, const TerrainConfig& config)
{
    for (int y = 0; y < height_; ++y) {
        for (int x = 0; x < width_; ++x) {
            estimateOneCell(x, y, now, config);
        }
    }
}

void TerrainLayer::updateDirty(const std::vector<int>& dirty_ids, double now, const TerrainConfig& config)
{
    std::vector<uint8_t> affected(ground_.size(), 0U);
    const int r = std::max(1, config.window_radius);

    for (int id : dirty_ids) {
        if (id < 0 || id >= static_cast<int>(ground_.size()))
            continue;

        const int cx = id % width_;
        const int cy = id / width_;

        for (int dy = -r; dy <= r; ++dy) {
            for (int dx = -r; dx <= r; ++dx) {
                const int x = cx + dx;
                const int y = cy + dy;

                if (inside(x, y)) {
                    affected[index(x, y)] = 1U;
                }
            }
        }
    }

    for (int id = 0; id < static_cast<int>(affected.size()); ++id) {
        if (!affected[id])
            continue;

        estimateOneCell(id % width_, id / width_, now, config);
    }
}

} // namespace rog_map
