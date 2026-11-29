// 声明JPSPlanner类，与cpp源码对应，告诉插件层有哪些接口可用

// 注意包含头文件时，路径要从include/后面的开始写（因为cmakelist已经定义了编译器去include/找头文件）

#ifndef JPS_PLANNER_H
#define JPS_PLANNER_H

#include <memory>
#include <vector>
#include <Eigen/Dense>
#include "nav2_jps_planner/jps_planner/map_util.h"

namespace JPS {

template <int Dim>
using Vecf = Eigen::Matrix<double, Dim, 1>;
template <int Dim>
using Veci = Eigen::Matrix<int, Dim, 1>;
template <int Dim>
using vec_Vecf = std::vector<Vecf<Dim>>;

// GraphSearch 的前向声明（其定义在你的 cpp 内部或单独头文件中）
class GraphSearch;

template <int Dim>
class JPSPlanner {
public:
    explicit JPSPlanner(bool verbose = false);

    void setMapUtil(const std::shared_ptr<MapUtil<Dim>>& map_util);
    int status();
    vec_Vecf<Dim> getPath();
    vec_Vecf<Dim> getRawPath();

    vec_Vecf<Dim> removeCornerPts(const vec_Vecf<Dim>& path);
    vec_Vecf<Dim> removeLinePts(const vec_Vecf<Dim>& path);

    vec_Vecf<Dim> getOpenSet() const;
    vec_Vecf<Dim> getCloseSet() const;
    vec_Vecf<Dim> getAllSet() const;

    void updateMap();
    bool plan(const Vecf<Dim>& start, const Vecf<Dim>& goal,
              double eps = 1.0, bool use_jps = true);

private:
    bool planner_verbose_;
    std::shared_ptr<MapUtil<Dim>> map_util_;
    std::shared_ptr<GraphSearch> graph_search_;
    std::vector<char> cmap_;
    vec_Vecf<Dim> path_;
    vec_Vecf<Dim> raw_path_;
    int status_ = 0;
};

}  // namespace JPS

#endif  // JPS_PLANNER_H