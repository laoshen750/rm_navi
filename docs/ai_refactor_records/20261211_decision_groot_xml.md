# decision Groot XML 适配记录

## User Intent
改造四个当前行为树 XML，适配 Groot。

## Scope
src/decision/src/rm_bt_decision/tree/{nav,stance,resource,recovery}_tree.xml。

## Out of Scope
ROS package.xml、历史备份、C++ 修改、Groot 在线监控、BT v4 升级、比赛策略调整。

## Explorer Findings
### Files inspected
四个 XML、bt_manager 注册表、节点头文件基类、providedPorts 实现、CMake BT v3 依赖。
### Active logic path
manager 加载 resource/nav/stance；nav include recovery_tree.xml。
### Data flow
实际节点由 factory 注册，XML TreeNodesModel 供 Groot 编辑显示；黑板共享方式保持。
### Risk notes
本次修改涉及比赛验证逻辑，采用最小改动策略。适配 Groot 1 / BehaviorTree.CPP v3，不声明兼容 Groot 2/v4。nav 原有两个执行根节点。
### Recommended modification boundary
仅当前四棵树和记录，保留策略分支与参数。

## Modifier Changes
### Files changed
- src/decision/src/rm_bt_decision/tree/nav_tree.xml
- src/decision/src/rm_bt_decision/tree/stance_tree.xml
- src/decision/src/rm_bt_decision/tree/resource_tree.xml
- src/decision/src/rm_bt_decision/tree/recovery_tree.xml
### Key changes
增加 XML 声明、版本说明、Action/Condition + ID 显式节点类型及 TreeNodesModel；端口类型、默认值、描述来自 providedPorts。nav 同时带 recovery 叶节点模型。
### Behavior preserved
叶节点数量、顺序和业务参数静态比较一致。保留原控制节点类型、include、_shared_blackboard。未调整高地门控、生命值阈值或姿态策略。
### Behavior intentionally adjusted
nav 增加唯一 NavigationRoot ReactiveSequence，先刷新状态再执行导航选择。删除普通 v3 SubTree 不使用的 _autoremap。移除 CheckRemoteExchangeCooldown 两处未声明且未读取的 branch 属性。空白 name 删除，其余名称保留。
### Notes
备份：src/decision/src/rm_bt_decision/src/backup/20261211_groot_xml/。
Groot 1 打开 tree/nav_tree.xml 等文件，保留四个文件相对位置用于解析 include。节点模型仅覆盖当前树使用的节点；未接入在线监控。

## Auditor Review
### Checks performed
- [x] 关键路径检查
- [x] diff 检查（与本轮备份比较）
- [x] grep 检查
- [x] XML / launch / yaml 检查（XML；未改 launch/YAML）
- [x] 用户允许范围内的测试或静态检查
- [ ] 如需构建，已取得用户明确许可（未获许可，未构建）

四棵 XML 解析、单根结构、装饰器子节点数量、节点注册名/类型、实例端口、include/子树 ID、叶节点顺序与业务参数保持检查通过。模型数量：nav 11、stance 13、resource 12、recovery 1。
### Issues found
未执行 Groot GUI 打开/保存回读、BehaviorTree.CPP 运行加载。其他已有 C++ 和策略问题不在本轮范围。
### Final result
PASS（仅静态检查）；未验证 GUI/运行。
