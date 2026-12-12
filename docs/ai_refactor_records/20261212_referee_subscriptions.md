# 伪裁判面板订阅覆盖改造记录

## User Intent

扩展独立 Python 窗口，覆盖决策接口订阅的主要消息，可单独测试 heat、cmd_vel 等黑板输入。

## Scope

修改 `src/decision/judeg_system/referee_panel.py`，按六个现行订阅分别发布单帧。

## Out of Scope

比赛树、控制器、消息定义、launch、自动连发、装甲板瞄准与目标注入。

## Explorer Findings

### Files inspected

核对了 `rm_bt_decision` 的 `ros_interface.cpp`、`main.cpp`、`bt_manager.cpp`、`blackboard.hpp`、`nav_zone.hpp`、launch、树 XML，及 `ros_interfaces/msg` 的订阅消息与嵌套状态类型。

### Active logic path

决策入口将共享黑板交给 ROS 接口节点；六个深度为 1 的订阅各自由回调写入黑板。

### Data flow

| 话题 | 面板输入及接收端语义 |
| --- | --- |
| `/sentry/game_info` | 比赛阶段、时间、金币、建筑血量、三个场地事件沿用原面板。 |
| `/sentry/online_info` | 热量、上限、冷却值直接映射；血量按接收端整数除以 4；同一余弹值写入两个黑板键。含能量、朝向、兑换、复活、姿态和六个剩余时间。 |
| `/sentry/offline_info` | 升降位置、可变形、进度、电容、航向对齐及初始偏航。回调收到无目标状态时清除 target_valid，历史目标位置可留在黑板。 |
| `/sentry/team_info` | 建筑血量，四名队友 ID、血量与 minimap 平面位置。坐标转换由接收端完成。 |
| `/sentry/radar_info` | 对方剩余及累计金币。六个协议槽的 ID 为 0，接收端写入空的有效目标列表。 |
| `/cmd_vel` | Twist 的线速度与角速度各三个分量，接收端整条写入 cmd_vel。 |

### Risk notes

每次点击均发送当前话题的完整快照。其他订阅同名话题的节点也可收到消息。比赛页保留原有手动坐标默认值及 manual_key=255。

### Recommended modification boundary

所有控件、验证及消息构造均位于独立工具内。

## Modifier Changes

### Files changed

- `src/decision/judeg_system/referee_panel.py`
- `docs/ai_refactor_records/20261212_referee_subscriptions.md`

### Key changes

新增按话题分页的表单和独立发布按钮。在线帧按接收端位段编码：info_1 从位 0、11、15、19、20、21 开始写入兑换及复活状态；info_2 位 0 表示脱战、1–11 表示可兑换量、12–13 表示基础姿态、14 表示激活许可、15 表示强化。info_3 的六个秒数分别从位 0、8、16、32、40、48 写入。

### Behavior preserved

原比赛页继续使用 GameInfo、原默认表单值和深度 1 的 publisher。使用一个独立 rclpy 节点和 Tk 事件循环。

### Behavior intentionally adjusted

用户可在同一窗口手动发布另外五种消息。速度默认全零，离线页与雷达页使用无目标快照。

### Notes

从工作区根目录加载 `install/setup.bash` 后运行 `/usr/bin/python3 src/decision/judeg_system/referee_panel.py`。

## Auditor Review

### Checks performed

- [x] 对照实际六个订阅的话题与消息类型。
- [x] 检查修改范围、diff 与空白。
- [x] 对照消息字段、协议位偏移、姿态枚举及黑板赋值。
- [x] 静态读取 launch，解析当前树 XML。
- [x] Python AST 解析和六种 ROS 消息序列化往返；检查热量上界、六种姿态、协议位、正负速度、队友字段与非法输入。
- [x] 在隔离 DDS 域将全部六个话题重映射到临时名称，以真实 Tk 按钮逐页触发，测试订阅者每次收到对应类型的一帧。
- [ ] 未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。

### Issues found

收发验证止于 ROS 订阅端，未启动比赛决策进程读取黑板，也未重新测量资源占用。

### Final result

PASS（六个话题及单帧发布验证）。
