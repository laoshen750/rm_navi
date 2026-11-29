#include "dbscan_cluster.hpp"

#include <cmath>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

#include <Eigen/Eigenvalues>

#include <pcl/common/centroid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>

namespace DBSCANCluster {

void DBSCANClusterAlg::configure(const ClusterConfig & config)
{
  config_ = config;
}

void DBSCANClusterAlg::processCloud(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & in_cloud, std::vector<Detected_Obj> & obj_list) const
{
  // 防御性编程
  obj_list.clear();
  if (!in_cloud || in_cloud->empty()) {
    return;
  }

  // 去掉地面以下、太高的干扰
  pcl::PointCloud<pcl::PointXYZ>::Ptr z_filtered(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::PassThrough<pcl::PointXYZ> pass; // 直通滤波器，滤掉某一维度上不在阈值范围内的点
  pass.setInputCloud(in_cloud);
  pass.setFilterFieldName("z");
  pass.setFilterLimits(config_.z_min, config_.z_max);
  pass.filter(*z_filtered);  // 输出点云

  if (z_filtered->empty()) {
    return;
  }

  // 下采样，体素滤波（建立体素格瓜分空间，用体素格中心代替整个体素中所有点）
  pcl::PointCloud<pcl::PointXYZ>::Ptr downsampled(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::VoxelGrid<pcl::PointXYZ> voxel;
  voxel.setInputCloud(z_filtered);
  voxel.setLeafSize(config_.leaf_size, config_.leaf_size, config_.leaf_size);
  voxel.filter(*downsampled);

  if (downsampled->empty()) {
    return;
  }

  clusterByDistance(downsampled, obj_list);
}


// 滤掉不在距离阈值的点
void DBSCANClusterAlg::clusterByDistance(
  const pcl::PointCloud<pcl::PointXYZ>::Ptr & in_cloud, std::vector<Detected_Obj> & obj_list) const
{
  if (!in_cloud || in_cloud->empty()) {
    return;
  }

  // 预分配容量，最大就是输入点云
  pcl::PointCloud<pcl::PointXYZ>::Ptr near_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  near_cloud->reserve(in_cloud->size());

  for (const auto & p : in_cloud->points) {
    const float dist = std::sqrt(p.x * p.x + p.y * p.y);
    if (dist <= config_.max_detection_range) {
      near_cloud->points.push_back(p);
    }
  }

  if (near_cloud->empty()) {
    return;
  }

  clusterSegment(near_cloud, config_.cluster_tolerance, obj_list);
}

// 核心DBSCAN
void DBSCANClusterAlg::clusterSegment(const pcl::PointCloud<pcl::PointXYZ>::Ptr & in_cloud,
  float max_cluster_distance,
  std::vector<Detected_Obj> & obj_list) const
{
  if (!in_cloud || in_cloud->empty()) {
    return;
  }

  // 去掉三维影响，只在xy平面做聚类
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_2d(new pcl::PointCloud<pcl::PointXYZ>);
  pcl::copyPointCloud(*in_cloud, *cloud_2d);
  for (auto & p : cloud_2d->points) {
    p.z = 0.0f;
  }

  // K近邻
  pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
  tree->setInputCloud(cloud_2d);

  // 状态标签，未分类、噪声、核心点最小邻居数
  constexpr int kUnclassified = 0;
  constexpr int kNoise = -1;
  const int min_pts = std::max(1, config_.dbscan_min_points);

  std::vector<bool> visited(cloud_2d->size(), false);
  std::vector<int> labels(cloud_2d->size(), kUnclassified);

  // 找半径内所有点，存距离和索引
  auto region_query = [&](int query_idx, std::vector<int> & neighbors) {
    std::vector<float> neighbor_sq_dists;
    tree->radiusSearch(
      cloud_2d->points[static_cast<size_t>(query_idx)], max_cluster_distance, neighbors, neighbor_sq_dists);
  };

  /*
  下面代码的作用是将点云分簇，每个中心点外若干层点被划分到一簇。
  即dbscan
  */

  int cluster_id = 0;
  for (size_t i = 0; i < cloud_2d->size(); ++i) {
    if (visited[i]) {
      continue;
    }
    visited[i] = true;

    // 对2d点云每一个点查找K近邻
    std::vector<int> neighbors;
    region_query(static_cast<int>(i), neighbors);
    if (static_cast<int>(neighbors.size()) < min_pts) {
      labels[i] = kNoise;  // 邻居太少 -> 噪声
      continue;
    }

    // 用deque做bfs，in_queue防止一簇内点重复入队，visited数组防止以入簇的的点被当作中心点
    ++cluster_id;
    std::deque<int> seed_queue;
    std::vector<bool> in_queue(cloud_2d->size(), false);
    // 划分簇（把k近邻放到cluster_id簇）
    for (const int idx : neighbors) {
      if (!in_queue[static_cast<size_t>(idx)]) {
        seed_queue.push_back(idx);
        in_queue[static_cast<size_t>(idx)] = true;
      }
      labels[static_cast<size_t>(idx)] = cluster_id;
    }

    while (!seed_queue.empty()) {
      const int current_idx = seed_queue.front();
      seed_queue.pop_front();

      // 已经被划归核心点的点不再循环查询K近邻
      if (!visited[static_cast<size_t>(current_idx)]) {
        visited[static_cast<size_t>(current_idx)] = true;
        std::vector<int> current_neighbors;
        region_query(current_idx, current_neighbors);
        if (static_cast<int>(current_neighbors.size()) >= min_pts) {
          for (const int n_idx : current_neighbors) {
            if (!in_queue[static_cast<size_t>(n_idx)]) {
              seed_queue.push_back(n_idx);
              in_queue[static_cast<size_t>(n_idx)] = true;
            }
          }
        }
      }

      // 把之前判断成噪声、还未分类的点归入当前簇（防止其他簇的成员加入）
      if (labels[static_cast<size_t>(current_idx)] == kUnclassified ||
          labels[static_cast<size_t>(current_idx)] == kNoise) {
        labels[static_cast<size_t>(current_idx)] = cluster_id;
      }
    }
  }

  // map<簇id，点索引列表>
  std::unordered_map<int, std::vector<int>> clustered_indices;
  clustered_indices.reserve(static_cast<size_t>(cluster_id));
  for (size_t i = 0; i < labels.size(); ++i) {
    const int label = labels[i];
    if (label > 0) {
      clustered_indices[label].push_back(static_cast<int>(i));
    }
  }

  for (const auto & cluster_kv : clustered_indices) {
    // clustered_idx是当前簇的点索引列表
    const std::vector<int> & cluster_idx = cluster_kv.second;
    if (static_cast<int>(cluster_idx.size()) < config_.min_cluster_size ||
        static_cast<int>(cluster_idx.size()) > config_.max_cluster_size) {
      continue;
    }   // 太小或太大都要舍去

    pcl::PointCloud<pcl::PointXYZ>::Ptr cluster(new pcl::PointCloud<pcl::PointXYZ>);
    cluster->reserve(cluster_idx.size());
    for (const int idx : cluster_idx) {
      // 构建簇点云时用原始输入点云
      cluster->points.push_back(in_cloud->points[static_cast<size_t>(idx)]);
    }
    if (cluster->empty()) {
      continue;
    }

    // 统计z范围与xy均值（用二维向量）
    float min_z = std::numeric_limits<float>::max();
    float max_z = -std::numeric_limits<float>::max();

    Eigen::Vector2f mean_xy = Eigen::Vector2f::Zero();
    for (const auto & p : cluster->points) {
      mean_xy.x() += p.x;
      mean_xy.y() += p.y;
      min_z = std::min(min_z, p.z);
      max_z = std::max(max_z, p.z);
    }
    mean_xy /= static_cast<float>(cluster->size());

    /*
    协方差矩阵PCA（刻画点在xy平面的分布方向和离散程度）。
    下面代码的作用是做特征分解，求出每个簇点云主方向，然后构造由向包围盒OBB
    */ 
    Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
    for (const auto & p : cluster->points) {
      const Eigen::Vector2f d(p.x - mean_xy.x(), p.y - mean_xy.y());
      covariance += d * d.transpose();
    }
    covariance /= static_cast<float>(cluster->size());

    Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> eig_solver(covariance, Eigen::ComputeEigenvectors);
    if (eig_solver.info() != Eigen::Success) {
      continue;
    }

    // 取主方向和与其正交的方向
    Eigen::Vector2f primary = eig_solver.eigenvectors().col(1).normalized();
    Eigen::Vector2f secondary(-primary.y(), primary.x());

    // 取每个点在primary、secondary上的投影值，求该轴上OBB范围（相对簇质心的范围）
    float min_p = std::numeric_limits<float>::max();
    float max_p = -std::numeric_limits<float>::max();
    float min_s = std::numeric_limits<float>::max();
    float max_s = -std::numeric_limits<float>::max();
    for (const auto & p : cluster->points) {
      const Eigen::Vector2f d(p.x - mean_xy.x(), p.y - mean_xy.y());
      const float proj_p = d.dot(primary);
      const float proj_s = d.dot(secondary);
      min_p = std::min(min_p, proj_p);
      max_p = std::max(max_p, proj_p);
      min_s = std::min(min_s, proj_s);
      max_s = std::max(max_s, proj_s);
    }

    // 定义length/width，primary对应方差最大的方向不是投影范围最长的方向（比如离群点多）
    // 保证长轴比短轴长
    float length = max_p - min_p;
    float width = max_s - min_s;
    if (width > length) {
      std::swap(length, width);
      std::swap(primary, secondary);

      // 这里要保证右手系
      if (primary.x() * secondary.y() - primary.y() * secondary.x() < 0.0f) {
        secondary = -secondary;
        std::swap(max_s, min_s);  // pr，同步取反
        min_s = -min_s;
        max_s = -max_s;
      }
      // Keep projection center consistent after axis swap.
      std::swap(min_p, min_s);
      std::swap(max_p, max_s);
    }

    const float c_p = 0.5f * (min_p + max_p);
    const float c_s = 0.5f * (min_s + max_s);
    const Eigen::Vector2f center_xy = mean_xy + primary * c_p + secondary * c_s;

    Eigen::Matrix3f basis = Eigen::Matrix3f::Identity();
    basis.col(0) = Eigen::Vector3f(primary.x(), primary.y(), 0.0f);
    basis.col(1) = Eigen::Vector3f(secondary.x(), secondary.y(), 0.0f);
    basis.col(2) = Eigen::Vector3f(0.0f, 0.0f, 1.0f);

    const float height = std::max(0.01f, max_z - min_z);

    Detected_Obj obj;
    obj.centroid = Eigen::Vector3f(center_xy.x(), center_xy.y(), 0.5f * (min_z + max_z));
    obj.size = Eigen::Vector3f(std::max(0.01f, length), std::max(0.01f, width), height);
    obj.orientation = Eigen::Quaternionf(basis);
    obj.track_id = -1;
    obj.vx = 0.0f;
    obj.vy = 0.0f;
    obj.speed = 0.0f;
    obj.dynamic_confirmed = false;

    const float box_length = obj.size.x();
    const float box_width = obj.size.y();
    const float box_height = obj.size.z();
    if (box_length > config_.max_valid_size || box_width > config_.max_valid_size ||
        box_height > config_.max_valid_size || box_length < config_.min_valid_size ||
        box_width < config_.min_valid_size || box_height < config_.min_valid_size) {
      continue;
    }

    obj_list.push_back(obj);
  }
}

}  // namespace DBSCANCluster
