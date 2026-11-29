
#pragma once

#include <limits>
#include <mutex>

#include <rog_map/prob_map.h>
#include <rog_map/field_layer.hpp>
#include <rog_map/map_query_interface.hpp>
#include <rog_map/performance_monitor.hpp>
#include <rog_map/prior_map.hpp>
#include <rog_map/projection_layer.hpp>
#include <rog_map/query_adapter.hpp>
#include <rog_map/rog_map_core/common_lib.hpp>
#include <super_utils/type_utils.hpp>
#include <fmt/color.h>

namespace rog_map {
    using namespace std;
    using super_utils::vec_Vec3i;
    using super_utils::RobotState;

    typedef pcl::PointXYZI PointType;
    typedef pcl::PointCloud<PointType> PointCloudXYZIN;

    class ROGMap : public ProbMap {
        const bool IS = true;
        const bool NOT = false;

        virtual const double getSystemWalltimeNow() = 0;

    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        // 禁止构造函数被隐式调用
        explicit ROGMap() = default;

        void init();

        ~ROGMap() override = default;

        rog_map::Config getMapConfig() const {
            return cfg_;
        }


        bool isLineFree(const Vec3f& start_pt, const Vec3f& end_pt,
                        const double& max_dis = 999999,
                        const vec_Vec3i& neighbor_list = vec_Vec3i{}) const;

        bool isLineFree(const Vec3f& start_pt, const Vec3f& end_pt,
                        Vec3f& free_local_goal, const double& max_dis = 999999,
                        const vec_Vec3i& neighbor_list = vec_Vec3i{}) const;

        bool isLineFree(const Vec3f& start_pt, const Vec3f& end_pt,
                        const bool& use_inf_map = false,
                        const bool& use_unk_as_occ = false) const;

        bool getNearestCellIs(const GridType& target_type,
                                const Vec3f& start_pos,
                                Vec3f& nearest_pt, const double& max_dis) const {
            return findNearestCellThat(IS, target_type, start_pos, nearest_pt, max_dis);
        }

        bool getNearestCellNot(const GridType& target_type,
                             const Vec3f& start_pos,
                             Vec3f& nearest_pt, const double& max_dis) const {
            return findNearestCellThat(NOT, target_type, start_pos, nearest_pt, max_dis);
        }

        bool getNearestInfCellIs(const GridType& target_type,
                           const Vec3f& start_pos,
                           Vec3f& nearest_pt, const double& max_dis) const {
            return findNearestInfCellThat(IS, target_type, start_pos, nearest_pt, max_dis);
        }

        bool getNearestInfCellNot(const GridType& target_type,
                             const Vec3f& start_pos,
                             Vec3f& nearest_pt, const double& max_dis) const {
            return findNearestInfCellThat(NOT, target_type, start_pos, nearest_pt, max_dis);
        }

        void probMapPosToGlobalIndex(const Vec3f & pos, Vec3i & id_g) const {
            this->posToGlobalIndex(pos, id_g);
        }

        void probMapGlobalIndexToPos(const Vec3i & id_g, Vec3f & pos) const {
            this->globalIndexToPos(id_g, pos);
        }

        void infMapPosToGlobalIndex(const Vec3f & pos, Vec3i & id_g) const {
            inf_map_->infMapPosToGlobalIndex(pos, id_g);
        }

        void infMapGlobalIndexToPos(const Vec3i & id_g, Vec3f & pos) const {
            inf_map_->infMapGlobalIndexToPos(id_g, pos);
        }


        void updateMap(const PointCloud& cloud, const Pose& pose);

        RobotState getRobotState() const;

        std::shared_ptr<MapQueryInterface> getQueryInterface() const {
            return query_;
        }

    protected:

        std::shared_ptr<ProjectionLayer> layer_;
        std::shared_ptr<DynamicLayer> field_;
        std::shared_ptr<QueryAdapter> query_;
        std::unique_ptr<PerformanceMonitor> performance_monitor_;
        uint64_t projection_sequence_{0};
        uint64_t mask_sequence_{0};
        uint64_t snapshot_sequence_{0};
        double last_field_update_time_{-std::numeric_limits<double>::infinity()};
        uint64_t field_sequence_{0};
        double last_field_stamp_{0.0};
        bool field_stale_{true};
        PriorMapData prior_map_;
        std::vector<uint8_t> fused_projection_mask_;
        std::vector<uint8_t> fused_projection_values_;
        std::vector<uint8_t> prior_projection_mask_;

        void updateMapInternal(const PointCloud& cloud, const Pose& pose);

        void refreshLayers();

        void refreshQuery();

        void rebuildFusedProjection(bool prior_enabled);

        virtual bool getPriorMapTransform(PriorMapTransform2D & transform) {
            (void)transform;
            return false;
        }

        void updateRobotState(const Pose& pose);

        bool findNearestCellThat(const bool & is, const GridType& target_type,
            const Vec3f & start_pos, Vec3f& nearest_pt, const double & max_dis) const ;

        bool findNearestInfCellThat(const bool & is, const GridType& target_type,
          const Vec3f & start_pos, Vec3f& nearest_pt, const double & max_dis) const ;

        mutable std::mutex robot_state_mutex_;
        RobotState robot_state_;
    };
}
