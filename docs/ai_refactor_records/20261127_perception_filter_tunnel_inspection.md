# 点云过滤与隧道算法定位记录

## User Intent
在 src/perception 中查找点云过滤逻辑、话题及过隧道相关算法。

## Scope
只读源码与启动配置，补充本记录。

## Out of Scope
不修改运行代码、参数，不构建，不执行 Git 写操作。

## Explorer Findings
### Files inspected
- src/perception/msg_convert/src/cloud_registered_crop_filter.cpp
- src/perception/msg_convert/config/cloud_registered_crop_filter.yaml
- src/perception/msg_convert/launch/cloud_registered_crop_filter.launch.py
- src/perception/rog_map/src/rog_map_ros/cloud_registered_crop_filter.cpp
- src/perception/rog_map/include/rog_map_ros/rog_map_ros2.hpp
- src/perception/rog_map/src/rog_map/projection_layer.cpp
- src/perception/rog_map/src/rog_map/rog_map.cpp
- src/perception/rog_map/src/rog_map/rog_map_visualizer.cpp
- src/perception/Point-LIO/src/preprocess.cpp
- src/perception/Point-LIO/src/laserMapping.cpp
- src/perception/icp_relocalization/src/gicp_filter.cpp
- src/navigation/navi2_bringup/launch/bringup_sim_full.launch.py
- src/navigation/navi2_bringup/params/sentry1.yaml
### Active logic path
bringup_sim_full 启动独立裁剪节点，默认加载 sentry1.yaml。该 YAML 中 ROGMap 内部 cloud_filter.enable=false，projection.enable=true。结论指仓库启动配置，未检查运行中的 ROS 图。
### Data flow
/cloud_registered → 独立高度/AABB裁剪 → /cloud_registered_filtered → local_costmap STVL。
/cloud_registered_full → ROGMap → 柱统计 → ProjectionLayer → 融合二维 mask → 距离场查询。
/aft_mapped_to_init 提供机器人位置；裁剪可视化为 /cloud_registered_crop_filter/markers。
### Risk notes
隧道分类使用占据高度跨度 H 与占据率 (N-1)*resolution/H，不直接测量连续净空。当前阈值为 H∈[0.26,0.6]m、占据率≤0.6。分类之后仍受障碍保持、mask 过滤及静态先验融合影响。transform_center 只变换框中心，框仍沿点云坐标轴对齐。
工作区已有 projection_layer.cpp、rog_map.cpp 的暂存修改，未改动；结论基于当前工作区文件。
### Recommended modification boundary
本次仅定位，不建议或实施策略修改。

## Modifier Changes
### Files changed
仅本记录。
### Key changes
记录定位结果。
### Behavior preserved
所有运行行为保持不变。
### Behavior intentionally adjusted
无。
### Notes
未执行多 Agent 流程。

## Auditor Review
### Checks performed
- [x] 关键路径检查
- [ ] diff 检查（无代码修改）
- [x] grep 检查（使用 rg）
- [x] XML / launch / yaml 检查（相关 launch/yaml 静态阅读）
- [x] 用户允许范围内的测试或静态检查
- [ ] 如需构建，已取得用户明确许可（未请求、未构建）
### Issues found
未进行运行时验证；不能由配置断言当前实际运行节点。
### Final result
PASS（源码定位完成，不代表运行验证通过）。
