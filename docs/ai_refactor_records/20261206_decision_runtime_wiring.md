# Decision Runtime Wiring 改造记录

## User Intent

梳理并调整 `/decision` 下 ROS interface、main、BT manager、blackboard：只保留实际存在/接入的功能，接通 ROS 执行链，清理未订阅 MPC 数据相关逻辑，核对黑板变量初始化。

## Scope

仅修改 `decision/src/rm_bt_decision` 的 blackboard、main、BT manager、ROS interface 源码和声明；按 `decision/docs/AGENTS.md` 在 `src/backup` 保存修改前快照。

## Out of Scope

不修改现有行为树 XML、CMake/package 配置及各节点实现；不运行构建；不覆盖用户已有工作区修改。

## Explorer Findings

### Files inspected

- blackboard.hpp、ros_interface.hpp/.cpp、main.cpp、bt_manager.hpp/.cpp
- 现有 action/condition 头文件和实现、tree 目录

### Active logic path

- main 创建 Blackboard、ROS interface 和 TransformUtils；MultiThreadedExecutor 处理 ROS 回调；BTManager 以 30 Hz tick resource/nav/stance 树。
- manager 原注册清单含多个在本包中找不到实现的类，树加载名称为 nav/stance/resource。
- ROS interface 当前创建 team/game/radar/offline/online/cmd_vel 订阅；MPC subscription 未创建，但保留了基于 MPC 消息的隧道检测函数和状态。

### Data flow

- referee/team/radar/sentry 回调写 blackboard；100 ms timer 从 blackboard 组装并发布 Behavior。
- 当前接口未订阅 MPC trajectory，也没有通过 odometry 回调更新 pose。
- 隧道节点读取 `time_accumulation`，旧初始化拼写为 `time_accumalation`。

### Risk notes

- 当前 source tree 的 nav_tree.xml、stance_tree.xml、resource_tree.xml 是空文件；新 manager 会明确报告缺失/空树并停止初始化。
- CMakeLists.txt/package.xml、若干历史节点头源文件存在独立问题，本次范围未修改。
- 用户已有的 main/blackboard/ROS interface 修改作为基线保留。

### Recommended modification boundary

修复四个文件中的生命周期接线、移除无订阅的数据路径、移除 manager 的幽灵节点注册，并保留当前存在的节点注册；初始化只保留当前代码读写的黑板 key。

## Modifier Changes

### Files changed

- `decision/src/rm_bt_decision/include/rm_bt_decision/blackboard.hpp`
- `decision/src/rm_bt_decision/include/rm_bt_decision/ros_interface.hpp`
- `decision/src/rm_bt_decision/src/main.cpp`
- `decision/src/rm_bt_decision/src/ros_interface.cpp`
- `decision/src/rm_bt_decision/src/bt_manager.cpp`

### Key changes

- main 现在实例化并 spin ROS interface/TransformUtils，将节点句柄放入 blackboard，并使用 `rm_bt_decision` 包 share 路径初始化 manager；处理初始化失败的清理路径。
- manager 只保留对应本地已实现节点的注册，清除没有实现的注册，并在解析树前检查 XML 文件不存在或为空。
- ROS interface 移除未实际创建订阅的 MPC 状态、隧道 timer 和辅助方法；移除从未使用的 `/cmd_vel` publisher 与未使用的 `current_mode` 局部读取。
- blackboard 修正 nav_zone include 与 tunnel 累积计时 key；补充 Sentry_BT 类型可见性。
- 四个被修改源码文件在改动前备份到 `decision/src/rm_bt_decision/src/backup/`。

### Behavior preserved

- 已建立的 referee/sentry subscriptions、其回调、Behavior publisher 和 timer 保留。
- resource/nav/stance 三树的 tick 顺序和频率未改变。
- 已有黑板 key 值以工作区原始版本为基线；本次只修正 `time_accumulation` 拼写和类型。

### Behavior intentionally adjusted

- 未订阅 MPC 消息的隧道检测不再运行，避免依赖空消息/未更新 pose 的伪检测。
- 没有对应实现的 BT 节点不再注册；空树会初始化失败并给出明确错误。

### Notes

用户要求“注释掉无订阅或未涉及函数/回调”；本次确认所有实际声明的 referee/sentry callbacks 都有对应订阅，因此未注释这些回调。

## Auditor Review

### Checks performed

- [x] 关键路径检查
- [x] diff 检查
- [x] grep 检查
- [x] XML / launch / yaml 检查（确认当前被 manager 加载的 XML 文件为空）
- [x] 用户允许范围内的静态检查（`git diff --check`）
- [x] 如需构建，已取得用户明确许可（未执行构建）

### Issues found

- 当前树文件为空，因而运行逻辑尚不能启动。
- 本次注册仅覆盖明确有声明和实现的节点子集；其他树节点实现冲突/不完整，不能在四文件范围内安全补齐。
- 未进行编译验证。

### Final result

NEEDS_FIX
