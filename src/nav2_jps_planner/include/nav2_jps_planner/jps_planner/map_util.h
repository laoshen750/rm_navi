/*把Nav2的nav2_costmap_2d::Costmap2D适配成JPS需要的格式 */

#ifndef JPS_PLANNER_MAP_UTIL_H
#define JPS_PLANNER_MAP_UTIL_H

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>
#include <Eigen/Dense>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/cost_values.hpp>

namespace JPS {

template <int Dim>
using Vecf = Eigen::Matrix<double, Dim, 1>;
template <int Dim>
using Veci = Eigen::Matrix<int, Dim, 1>;

template <int Dim>
class MapUtil {
    static_assert(Dim == 2, "Nav2 Costmap2D supports only 2D maps");
public:
    using Ptr = std::shared_ptr<MapUtil<Dim>>;

    MapUtil() = default;

    void setCostmap(nav2_costmap_2d::Costmap2D* costmap) {
        costmap_ = costmap;
        dim_(0) = costmap_->getSizeInCellsX();
        dim_(1) = costmap_->getSizeInCellsY();
        origin_(0) = costmap_->getOriginX();
        origin_(1) = costmap_->getOriginY();
        resolution_ = costmap_->getResolution();
    }

    Veci<Dim> getDim() const { return dim_; }
    Vecf<Dim> getOrigin() const { return origin_; }
    double getResolution() const { return resolution_; }

    bool isOccupied(const Veci<Dim>& pn) const {
        if (!inBounds(pn)) return false;
        unsigned int idx = costmap_->getIndex(pn(0), pn(1));
        return costmap_->getCost(idx) >= nav2_costmap_2d::LETHAL_OBSTACLE;
    }

    bool isFree(const Veci<Dim>& pn) const {
        if (pn(0) < 0 || pn(0) >= dim_(0) || pn(1) < 0 || pn(1) >= dim_(1))
            return false;
        return !isOccupied(pn);
    }

    bool isUnknown(const Veci<Dim>& pn) const {
        if (!inBounds(pn)) return false;
        unsigned int idx = costmap_->getIndex(pn(0), pn(1));
        return costmap_->getCost(idx) == nav2_costmap_2d::NO_INFORMATION;
    }

    bool isBlocked(const Vecf<Dim>& p1, const Vecf<Dim>& p2) const {
        // 简单的线段碰撞检测，可替换为更精确的 Bresenham
        Veci<Dim> p1i = floatToInt(p1);
        Veci<Dim> p2i = floatToInt(p2);
        int dx = std::abs(p2i(0) - p1i(0));
        int dy = std::abs(p2i(1) - p1i(1));
        int steps = std::max(dx, dy);
        for (int i = 0; i <= steps; ++i) {
            double t = (steps == 0) ? 0.0 : static_cast<double>(i) / steps;
            Veci<Dim> pi;
            pi(0) = static_cast<int>(std::round(p1i(0) + t * (p2i(0) - p1i(0))));
            pi(1) = static_cast<int>(std::round(p1i(1) + t * (p2i(1) - p1i(1))));
            if (!isFree(pi)) return true;
        }
        return false;
    }

    Vecf<Dim> intToFloat(const Veci<Dim>& pn) const {
        Vecf<Dim> pf;
        pf(0) = origin_(0) + (pn(0) + 0.5) * resolution_;
        pf(1) = origin_(1) + (pn(1) + 0.5) * resolution_;
        return pf;
    }

    Veci<Dim> floatToInt(const Vecf<Dim>& pf) const {
        Veci<Dim> pn;
        pn(0) = static_cast<int>(std::floor((pf(0) - origin_(0)) / resolution_));
        pn(1) = static_cast<int>(std::floor((pf(1) - origin_(1)) / resolution_));
        return pn;
    }

private:
    bool inBounds(const Veci<Dim>& pn) const {
        return costmap_ && pn(0) >= 0 && pn(0) < dim_(0) &&
               pn(1) >= 0 && pn(1) < dim_(1);
    }
    nav2_costmap_2d::Costmap2D* costmap_ = nullptr;
    Veci<Dim> dim_;
    Vecf<Dim> origin_;
    double resolution_ = 0.05;
};

}  // namespace JPS

#endif  // JPS_PLANNER_MAP_UTIL_H