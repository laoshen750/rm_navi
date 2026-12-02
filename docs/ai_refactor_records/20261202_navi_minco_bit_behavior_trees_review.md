# navi_minco_bit 三棵行为树与全部节点代码解读记录

## User Intent

结合 nav_tree、stance_tree、resource_tree 的 XML 编排及 src 下全部 .cpp，解释整体决策与每个节点的实现。

## Scope

只读分析 Walker152/navi_minco_bit 的 src/decision/bt_manager，补充本说明。源码从 GitHub master 压缩包读取，归档元数据中的提交为 `8288b7520ecb635bb27f16b0d49e3cf304f37a72`。以下链接固定到该提交，避免 master 后续变化使说明失准。

下载归档 SHA256：`aba506190d1cd8cafb7855755d7f783533a6db87743321d4af453b1c33215fc2`。

## Out of Scope

不修改本地或远端运行代码、参数，不构建，不提交。下位机执行、ROS 实际运行和外部 Nav2 库实现没有进行运行验证。用户所说 src 按 src/decision/bt_manager/src 解释，该目录共 18 个 .cpp；导航动作定义在头文件，也已检查。

## Explorer Findings

### Files inspected

全部 18 个 .cpp、六份行为树 XML、launch、CMakeLists.txt，以及 blackboard.hpp、nav_action.hpp、各节点声明、area.hpp、nav_zone.hpp 等关联头文件。文末附逐文件索引、79 个注册节点的实现说明和去除注释后的 XML。

### Active logic path

#### 1. 调度与行为树语义

main.cpp 创建一个共享 BT::Blackboard，把 ROS 接口、TF 工具、节点指针放入黑板；ROS 回调在独立执行器线程运行。SentryBTManager 加载五棵树，其中 nav_tree include recovery_tree。

main.cpp 调用 run(30.0)，每轮按 `resource → tactical → nav → stance → gimbal` 顺序各 tick 一次。五棵树不是同一棵树中的 Fallback：资源树成功或 RUNNING 不会自动阻止导航树、姿态树执行。导航是 main_tree 指针指向的树，不代表其他树受它的返回状态控制。

- ReactiveFallback：从左到右尝试，第一个 SUCCESS/RUNNING 分支接管；每轮重新检查高优先级分支，切换时中断原运行分支。
- ReactiveSequence：每轮从前往后重查；任何节点 FAILURE 阻断后续节点，RUNNING 表示本轮尚未完成。
- Sequence：某个子节点 RUNNING 时通常从该子节点继续，不会像 ReactiveSequence 那样每轮重查前面的成功条件。
- Fallback：依次找可执行分支；与 ReactiveFallback 的差异在运行中的重新评估方式。
- ForceSuccess：将终态 FAILURE/SUCCESS 变为 SUCCESS；RUNNING 仍保持 RUNNING，不能理解为无条件跳过运行中的动作。
- Inverter：翻转 SUCCESS/FAILURE，保留 RUNNING。
- XML 的标签对应注册类型，name 是实例名；不同实例可有不同成员状态，即使 name 重复也不是同一个对象。

#### 2. nav_tree 的实际优先级

先执行三个刷新步骤，再进入 NavPriorityRoot：

1. ForceSuccess(CheckTargetLocked)：更新 not_aim_enemy 等信息，不会因锁定失败阻止导航；追踪导航分支实际被注释。
2. ForceSuccess(UpdateOutpostAttackState)：每轮推进前哨攻击状态机，避免被高优先级导航短路。
3. ForceSuccess(UpdateHighlandFallbackState)：记录是否曾上高地并锁存兜底状态。虽然相邻注释写 TEMP_DISABLED，此节点并没有被注释。

NavPriorityRoot 的实际顺序如下，数字按 XML 顺序，不按 name 中的 Priority 数字推断：

| 顺序 | 分支 | 实际逻辑 |
|---|---|---|
| 1 | TunnelRecoverySubTree | 隧道停留满 15 秒后进入最多 10 秒脱困；RUNNING 时抢占其他导航 |
| 2 | Priority0OutpostHealthRecovery | outpost_retreat_active 为真，设 RETREAT，去 HOME |
| 3 | HighlandFallbackLine | 高地兜底锁存后进入独立导航优先级，屏蔽后面的普通主线 |
| 4 | Priority0ManualOverride | control_mode 为 MANUAL_CONTROL；进攻战术去敌堡，否则去操作手指定点 |
| 5 | Priority1AutoOutpostAttack | 剩余时间 0..420、前哨自动攻击状态、普通战术，设 RESPONSE，去敌前哨 |
| 6 | Priority1AttackEnemyFortAfter2Min | 仅检查 tactical_mode=attack，设 RESPONSE，去敌堡；节点名不等于本分支有时间检查 |
| 7 | Priority2MidSupplyWindow | 剩余 150..180 秒，优先低血补给，其次弹药<100 回家 |
| 8 | Priority3GlobalResourceAndEarlySpecial | 低血回血 → 弹药<50回家 → 英雄守护 → 手动重新允许打前哨/防守占堡 |
| 9 | Priority5TrackPatrol | 剩余301..390秒选巡逻分支0；0..300秒选分支3；选点→导航→等待 |

高地兜底内部顺序为：手动接管 → 血量<40触发且恢复到90才退出的回血 → 弹药<50回家 → 巡逻分支3。兜底巡逻有0..360和360..420两个时间段，实际都选分支3。普通英雄守护的自动开/关时间窗被注释，兜底内部的 HeroGuard 分支也被注释，但整个高地兜底线仍启用。兜底中 ForceSuccess 会吞掉终态导航失败，因此兜底已激活时不一定会跌落到普通主线。

普通主线中，中段回血和全局回血的触发值均为 health<50；只要 current_mode 已是 RETREAT，就保持到 health>=90。因此 RETREAT 是共享锁存条件，不只表示某一个回血节点自己触发的撤退。弹药补给分支也会写 RETREAT，下一轮可能被更靠前的回血条件接管。中段/全局弹药分支的敌区限制均被注释，实际直接回 HOME。

普通特殊响应分支中，英雄守护检查 hero_guard_active 并写 RESPONSE，目标6；normal战术+outpost_manual_attack_active去敌前哨；defend战术+fort_occupation_status==0去己堡。当前 tactical_tree 的自动防守分支被注释，所以正常运行主要输出 normal/attack；保留的 defend 导航分支不能仅因存在就认为常规可达。

#### 3. 前哨状态机与高地状态机

UpdateOutpostAttackState 有 WAITING/AUTO_ATTACK/RETREAT/DONE 四种成员状态。开赛 game_status==4 时，有敌前哨血量且未被标记停打就进入 AUTO_ATTACK。AUTO_ATTACK 阶段 health<=50 进入 RETREAT、计数加1，并开启最初5秒强化防御窗口。RETREAT 阶段必须同时满足血量>=90与撤退已过5秒才退出，不要求检查是否实际在补给区。

退出撤退时，敌前哨血量<=0、enemy_outpost_destroyed为真、或累计撤退次数>=3，任一满足就 DONE；否则再次 AUTO_ATTACK。这里 enemy_outpost_destroyed 也被用作“停止前哨攻击”策略开关，不一定代表物理建筑已被摧毁。DONE 后若操作手 B 将该开关切回 false，产生 manual_attack 状态，供低优先级特殊响应使用。

状态机在导航选择之前推进，不额外要求当前真的走自动前哨导航。因此若 phase 仍是 AUTO_ATTACK，即使高优先级手动/高地线正在运行，低血条件仍可能令它进入专项撤退。

UpdateHighlandFallbackState 在比赛中先检查当前位置是否进过 highland_zone；若从未进入且剩余时间<=340秒，则 highland_fallback_active 锁存为真。本局后续上高地也不会解除；赛前/新局重置。这就是它对普通主线影响很大的原因。

#### 4. 导航目标与执行

SetCoordinate 只把 area.hpp 中 nav_points[goal] 写入 nav_goal，不发送导航。当前 RMUC_AREA 生效：HOME=(3.0,2.6)，BONUS=(12.8,5.5)，ENEMY_OUTPOST=(15.2,11.2)，OWN_FORT=(7.2,7.5)，ENEMY_FORT=(22.0,7.5)，OWN_OUTPOST=(12.1,3.9)，HERO_GUARD=(8.8,13.6)。

NavigateToPoseAction 是 MapsToPoseAction 的别名，实现位于 include/bt_manager/action/nav_action.hpp。它读取黑板目标，发送 navigate_to_pose action，frame=map，orientation.w=1；目标变化超过1cm更新正在执行的 goal。当前模式 PATROL 且耗时>30秒时选下一个巡逻点，虽然日志仍写15秒。取消/失败返回 FAILURE；halt 调用 Nav2 基类取消处理。

SetManualOverrideGoal 持续写手动目标；目标变动>1cm重置成员计时。距目标<=0.5m连续10秒后退出手动（敌方防守区内目标改成30秒），总耗时>=60秒也退出；写 AUTO/PATROL并返回FAILURE，使Fallback继续往下选。手动进攻敌堡分支没有调用该节点，不能把这套超时套在手动冲堡上。

SelectPatrolPoint 按 tactical_mode、patrol_branch 和共享 patrol_index 取点，随后立即把索引加1，写AUTO/PATROL/nav_goal。分支0当前为(20.2,14.0)，分支3为(11.0,12.2)、(9.4,4.7)，各点等待5秒。Wait 再从已递增的 patrol_index 取等待时长，所以代码取的是下一索引的时长；当前这些点全是5秒，表现被掩盖。巡逻使用普通Sequence，导航或Wait运行中不会逐轮重查该Sequence开头的时间窗。

#### 5. stance_tree 的实际优先级

根节点先 CheckTunnelDeformation 更新升降/准备状态，再 UpdateStanceDuration 记姿态时长，然后从左到右执行：

| 顺序 | 条件 | 姿态/附加动作 |
|---|---|---|
| 1 | attack战术且处于过洞场景 | DEFEND + TunnelGyroAlignAction，关闭小陀螺 |
| 2 | 其他过洞场景 | MOVE + TunnelGyroAlignAction，关闭小陀螺 |
| 3 | 敌方防守区掉血，距最后掉血不足5秒，强化防御可用 | ENHANCED_DEFEND；本分支不改gyro |
| 4 | 有效目标ID=2且机器人在楼梯区，强化攻击可用 | ENHANCED_ATTACK；本分支不改gyro |
| 5 | 有效操作手强化覆盖 | 直接写指定强化姿态；不改gyro |
| 6 | 前哨撤退最初5秒，或前哨目标下本局一次掉血触发 | ENHANCED_DEFEND；本分支无强化配额检查 |
| 7 | 敌区最近5秒受击、强化防御可用，并且非attack或已到敌堡交战圈 | ENHANCED_DEFEND + gyro幅值80 |
| 8 | attack战术 | 到敌堡0.4m圈内：DEFEND/强化DEFEND+gyro80；圈外：MOVE/强化MOVE+零gyro+复用航向对齐 |
| 9a | RESPONSE、目标是敌前哨、人在前哨观察区、pitch为UP | gyro40；交战且强化可用就ENHANCED_ATTACK，否则ATTACK |
| 9b | 热量>=200 | gyro40；按普通强化规则选ATTACK或ENHANCED_ATTACK |
| 10 | 交战且health>=50 | gyro80；ATTACK或ENHANCED_ATTACK |
| 11 | 交战且health<=50 | gyro80；DEFEND或ENHANCED_DEFEND；恰好50时前一分支先命中 |
| 12 | 电容<=30或脱战 | gyro40；MOVE或ENHANCED_MOVE |
| 13 | 兜底 | gyro80；DEFEND或ENHANCED_DEFEND |

所有ChangeStance统一受能量覆盖：energy_ratio==BELOW_1时实际输出MOVE。ChangeStance虽然继承StatefulActionNode，但正常代码写desired_stance后立即SUCCESS，不等待current_stance反馈，不会阻塞其后的对齐动作。

CheckShouldEnhanceStance 先检查能量不是BELOW_1，强化配额>=min_remaining_sec（XML为1）。force_if_available=true直接成功；否则只剩“比赛剩余<=60秒且配额>=5秒”条件。累计170秒触发被硬编码false禁用，因此XML中accumulated_threshold=170不能解释为现行触发条件。强化配额由裁判反馈，不由UpdateStanceDuration本地递减。

UpdateStanceDuration 用裁判剩余时间的下降量累计；只接受1..5秒的差值，强化攻击/防御/移动分别计入对应普通类别。CheckManualStanceOverride没有独立墙钟超时，只查对应强化配额；配额<=0解除覆盖，能量不足则本轮失败但不自动清除覆盖标志。

SetGyroState 的40/80为端口声明的rpm。random_speed=false不等于转向恒定：估算发射量=300+累计买弹请求+每过60秒100发-当前余弹，超过200后按0.1..0.2Hz计算相位翻转符号。random_speed=true另加1+0.3*sin(yaw)调幅，并非真正随机抽样。多个高优先级姿态分支不写gyro，因而继承先前值。

CheckEnemyDefenseHealthDrop 与 CheckEnemyAreaRecentlyHurt 是两个不同实例逻辑。前者每次敌区掉血刷新5秒窗口，没有“长时间未tick重建基线”处理，优先级更高；后者增加了超过1秒未tick后的基线重建，且只在health>0时激活。二者不能合并解释为一个节点。

#### 6. 隧道完整链路

ros_interface 每100ms读取最近/opt_path轨迹。机器人位于某变形区，且该区对应隧道内累计命中至少5个轨迹点时锁存through_tunnel和隧道索引。进入后直到离开该隧道解除；尚未进入时离开所有变形区也解除。current_in_tunnel由当前位置直接查矩形；nearest_tunnel_idx优先用锁存/匹配/当前变形区，最后才按隧道中心距离兜底。

CheckTunnelDeformation令“已在隧道，或在变形区且计划过洞”为准备场景；准备时desired_lifter_pos=BOTTOM，否则TOP。tunnel_ready=准备场景 && lifter_current_pos==BOTTOM && tunnel_yaw_aligned。对齐完成标志来自/sentry/offline_info，不由BT本地误差计算生成。

CheckCrossZoneTransition虽然计算了是否跨己方/敌方/高地，但返回条件实际上是current_in_tunnel || (in_transform_zone && through_tunnel)，need_cross_zone只用于日志。

TunnelGyroAlignAction选择area.hpp配置航向：固定对齐直接用配置值，否则在己方/敌方防守区用配置值，在其他位置用配置值+π并归一化。实例选定后保持，写tunnel_align_active和角度，关闭gyro，并一直返回RUNNING。它不因为对齐完成而SUCCESS；离开场景后由上级抢占/halt关闭请求。冲堡接近阶段reuse_existing_target=true直接沿用黑板角度；若此前未选过，该键初值为0度。

导航树的TunnelTimeoutBackoutAction独立按当前位置计时，进入隧道15秒后写tunnel_escape_active、tunnel_escape_cmd_vel及cmd_vel，RUNNING抢占普通导航。脱困速度来自四个隧道配置，依次为(0,+0.5)、(0,-0.5)、(-0.5,0)、(+0.5,0)m/s，配置注释为世界方向；退出隧道SUCCESS，脱困超过10秒FAILURE并重置，可重新计时。它没有重新推断哪侧才是入口。

当前bt_manager只在Behavior消息中发送脱困速度，没有调用cmd_vel_pub->publish。ControlThroughTunnel这种切controller_server参数的旧节点虽注册，却没有在生效XML中使用。

#### 7. resource_tree

只有三个生效分支：免费复活 → 冲堡变形区一次远程买血 → 普通补给买弹。

免费复活：CheckHealth(less,0)使用<=，然后CheckCanFreeResurrect，RequestReviveAction首次写revive_request=1并RUNNING，下次tick清0并SUCCESS，halt也清0。若仍满足条件会再次请求，不等待“复活确认”的action结果。金币立即复活分支被注释。

冲堡买血：比赛进行中、剩余0..120秒、tactical_mode=OFFENSIVE、current_mode=RESPONSE、人在transform_zone[1]或[3]且本窗口尚未请求，CheckAttackFortHealthExchangeNeeded返回SUCCESS并先锁存requested_=true；下一节点要求coin>=100，随后RequestRemoteHealthExchangeAction写remote_health_request=成功兑换次数+1。本分支不检查血量，不使用通用远程冷却，也不等待兑换确认。先锁存后检查金币意味着第一次满足位置条件但金币不足时，仍会消耗本窗口机会。

普通买弹：人在own_supply_zone或own_outpost_buff_zone，bullets_remaining<150，coin>=100，距上次放行至少5秒，执行AccumulateAmmoPurchase(step=50)。实际增量=max(50,100-ammo)，累加到ammo_purchase_total；不是每次无条件买50，也不是直接把弹量补到150。冷却条件一放行就记时间，不依赖裁判确认。

通用远程买血、远程买弹的XML都被注释，不能算当前策略。

### Data flow

#### 输入与输出

- /sentry/game_info：比赛剩余时间、game_status、金币、敌方建筑血量、能量机关状态、堡垒占领、手动点/按键。
- /sentry/team_info：己方基地/前哨血量、队友位置；位置通过minimap→map转换。
- /sentry/radar_info：敌方机器人及金币信息。
- /sentry/online_info：血量、余弹、热量、能量、脱战、当前姿态、兑换计数、复活能力、强化时间。
- /sentry/offline_info：目标有效性、装甲ID/位置、升降反馈、变形状态、电容、航向对齐完成反馈。
- /aft_mapped_to_init：位置；代码尝试用base_link→map的x/y覆盖里程计位置，但保留原里程计orientation。
- /opt_path：MPC轨迹缓存，供隧道识别。
- navigate_to_pose action：导航目标。
- /sentry/behaivor_send：每100ms发送Behavior，注意原代码话题拼写就是behaivor。承载姿态、gyro、升降、隧道准备/就绪/角度/脱困速度、资源请求、云台字段。
- /cmd_vel：有订阅和publisher对象，但当前文件没有发布调用；黑板写cmd_vel不等同于ROS发速度。
- /sentry/area_markers：1Hz可视化，与决策无关。

#### 关键黑板读写关系

| 键 | 主要写者 | 主要读者 |
|---|---|---|
| tactical_mode | 初始化、战术树SetTacticalMode | 资源/导航/姿态/云台节点 |
| current_mode | 导航条件/动作、前哨状态机、巡逻超时切点 | 资源冲堡判断、姿态前哨判断、导航执行 |
| nav_goal | SetCoordinate、SetManualOverrideGoal、SelectPatrolPoint、导航超时切点 | NavigateToPoseAction、CheckOutpostTarget、CheckOutpostLowHealthDefend |
| desired_stance | ChangeStance、ApplyManualStanceOverride | Behavior发布 |
| current_stance | 在线反馈解析 | ChangeStance、UpdateStanceDuration |
| desired_lifter_pos | CheckTunnelDeformation | Behavior发布 |
| use_gyro_mode / gyro_vel | SetGyroState、TunnelGyroAlignAction | Behavior发布 |
| through_tunnel / current_in_tunnel / nearest_tunnel_idx | ROS轨迹/位置检测 | 姿态准备/过洞/对齐 |
| tunnel_yaw_aligned | 下位机反馈；非准备场景也会被BT清false | CheckTunnelDeformation |
| tunnel_escape_active / tunnel_escape_cmd_vel | TunnelTimeoutBackoutAction | Behavior发布 |
| outpost_* | UpdateOutpostAttackState | 导航与姿态树 |
| enemy_outpost_destroyed | 初始化、前哨状态机、操作手B | 前哨状态机与有关节点 |
| ammo_purchase_total | AccumulateAmmoPurchase | Behavior发布、gyro转向估算 |
| remote_*_request / revive_request | 资源动作；部分复活字段由发布回调清零 | Behavior发布 |

Resource先于tactical/nav执行，所以这一轮tactical/nav写的新模式通常要到下一轮资源判断才会读取；stance在nav之后能看到本轮导航目标；gimbal在stance之后，姿态树对pitch_mode的判断可能使用上一轮云台结果。ROS回调并发更新共享黑板，各字段逐个读取不是整个决策周期的原子快照。

#### 支撑树

tactical_tree：操作手MANUAL_CONTROL且手动点在敌堡1m圈内，或比赛最后120秒曾检测到big_energy_status==1，则attack；否则normal。大能量触发在最后120秒窗口内锁存，不要求状态每轮持续为1。防守条件整段XML被注释。

gimbal_tree：前哨RESPONSE目标且人在观察区→pitch UP；否则pitch DOWN并按战术/位置选择扫描角。区域优先级为楼梯→己前哨→敌防守→己防守→高地，区外全角扫描。TrackTargetAction不在当前XML中，不能说云台树目前有自瞄追踪分支。

### Risk notes

以下是静态代码事实或待验证影响，没有修改策略：

1. 高地兜底虽然带TEMP_DISABLED注释，实际启用且会锁住普通导航主线。
2. 全局低血/补弹低于自动打前哨与attack冲堡；不能概括成“任何时候低血先回家”。前哨专项撤退另有更高优先级。
3. health来自整数self_health/4后存float，阈值实际按截断后的百分比使用；不是原始血量点数。
4. CheckHealth/CheckHeat/CheckCapacitorCapacity的greater/less是>=/<=；CheckAmmoLow是严格<；CheckCoinRemaining的greater是>=、less是严格<。恰好50时交战攻击分支优先命中。
5. ChangeStance不等实际反馈；多个姿态分支不更新gyro，旧值会继续保留。
6. 普通强化累计170秒触发禁用；前哨固定强化防御分支又绕过配额检查，二者是不同路径。
7. 冲堡买血条件提前锁存，后续金币失败不会自动恢复本次机会。
8. 免费复活脉冲通常只有一个BT周期（约33ms），发送timer为100ms，有被漏采的时序风险；未实测是否发生。
9. 手动键处理前有manual_point_changed门控，转换后的手动点变化<1mm直接return，按键变化本身不够；case 0是数值0，不是ASCII字符'0'。
10. 导航树/姿态树没有统一“已开赛且存活”门控；资源复活分支成功不代表其他树停止。
11. 导航巡逻超时是30秒，日志写15秒；Wait读下一巡逻索引的等待时长。
12. CheckTargetLocked含函数static的last_seen_time/tick_count，不同实例共享；ChangeStance::last_change_time_也类级共享。其他状态机/条件大多用实例成员持久化；不能把Condition当成无副作用纯函数。
13. 轨迹检测使用缓存/opt_path，没有在该检测函数检查消息新鲜度；坐标含义依赖上下游约定。当前位姿x/y与orientation的来源也不同。
14. registered不等于active；禁用节点的参数恢复问题不能直接说成当前过洞流程的行为。

### Recommended modification boundary

本次只解释现状；若后续改策略，应分别确认导航优先级、前哨/高地锁存、姿态与gyro共同输出、资源请求时序。不得把上述静态观察自动转换成代码修改。

## Modifier Changes

### Files changed

仅本记录文件。

### Key changes

提供整体调度、三树逐分支解释、节点实现索引、禁用节点说明及源码固定链接。

### Behavior preserved

本地与远端运行代码、参数保持原状；保留本地已有修改。

### Behavior intentionally adjusted

无。

### Notes

仅使用源码读取、rg、Python静态解析和文档写入；未使用多Agent、writingplans或Git写操作。

## Auditor Review

### Checks performed

- [x] 关键路径检查：main→注册/加载→tick顺序→XML→节点→黑板/ROS
- [x] 修改范围检查：本次仅新增本记录，已有工作区修改未触碰
- [x] rg检查：节点定义、注册、字段读写、topic及调用链
- [x] 六份XML语法解析与生效标签检查：均通过，未发现未知自定义节点标签
- [x] 全部18个.cpp覆盖；补查头文件内NavigateToPoseAction
- [x] 79个注册节点覆盖：52个出现在生效XML，27个未出现在生效XML
- [x] 节点说明与注册集合一一对应；固定源码链接路径/行号有效；Markdown代码围栏成对
- [ ] 构建：未授权，未执行

### Issues found

见Risk notes。静态定位与说明完成，不表示运行时策略正确性已验证。

### Final result

PASS（源码解读与覆盖检查）；未执行构建：AGENTS.md 禁止在未获用户明确许可前运行构建命令。


## 附录 A：全部源码文件索引

- [src/action/auto_actions.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp)：845 行。
- [src/action/change_stance_action.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/change_stance_action.cpp)：396 行。
- [src/action/gimbal_action.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/gimbal_action.cpp)：159 行。
- [src/action/recovery_actions.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/recovery_actions.cpp)：177 行。
- [src/action/resource_actions.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/resource_actions.cpp)：125 行。
- [src/action/tactical_action.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/tactical_action.cpp)：83 行。
- [src/area_visualizer.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/area_visualizer.cpp)：319 行。
- [src/bt_manager.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/bt_manager.cpp)：193 行。
- [src/condition/auto_conditions.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp)：987 行。
- [src/condition/change_stance_condition.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp)：935 行。
- [src/condition/gimbal_condition.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/gimbal_condition.cpp)：60 行。
- [src/condition/recovery_conditions.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/recovery_conditions.cpp)：4 行。
- [src/condition/resource_conditions.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp)：386 行。
- [src/condition/tactical_condition.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/tactical_condition.cpp)：72 行。
- [src/main.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/main.cpp)：66 行。
- [src/param_manager.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/param_manager.cpp)：55 行。
- [src/ros_interface.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/ros_interface.cpp)：576 行。
- [src/utils/tf_utils.cpp](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/utils/tf_utils.cpp)：198 行。

额外关键实现：[导航动作头文件](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/include/bt_manager/action/nav_action.hpp)、[区域/固定点/巡逻表](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/include/bt_manager/utils/area.hpp)、[黑板初始化](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/include/bt_manager/blackboard.hpp)。

## 附录 B：79 个注册节点逐个说明

下列“未启用”指六份当前XML去除注释后没有该标签，仍可能已编译/注册。相同类型的不同XML实例端口值不同，实际阈值以正文和附录C为准。

### AccumulateAmmoPurchase

- 实现：[src/action/auto_actions.cpp:501](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L501)
- 当前调用：resource_tree.xml
- 逻辑：读取余弹、金币、累计请求；request=max(step,100-ammo)，累加ammo_purchase_total，SUCCESS。金币<10且还有弹时直接SUCCESS跳过；没弹仍可请求。当前XML之前要求金币>=100，因此这段低币逻辑通常不会触发。

### ApplyManualStanceOverride

- 实现：[src/action/change_stance_action.cpp:385](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/change_stance_action.cpp#L385)
- 当前调用：stance_tree.xml
- 逻辑：直接将manual_override_stance写desired_stance并SUCCESS；依赖前置CheckManualStanceOverride保证合法，不更新gyro。

### ChangeMapAction

- 实现：[src/action/auto_actions.cpp:553](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L553)
- 当前调用：未启用
- 逻辑：组装map_dir/map_name.yaml，经ParamManager请求/map_server/load_map；static last_map_name避免重复；当前tick没有等待加载成功，也不按changeMap返回值FAILURE。当前XML未使用。

### ChangeStance

- 实现：[src/action/change_stance_action.cpp:230](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/change_stance_action.cpp#L230)
- 当前调用：stance_tree.xml
- 逻辑：解析普通/强化姿态字符串及数值，能量BELOW_1一律改MOVE；写desired_stance。即使current_stance未到位也SUCCESS，更新共享last_change_time_；onHalted为空，不恢复前姿态。

### ChangeTacticalAction

- 实现：[src/action/tactical_action.cpp:42](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/tactical_action.cpp#L42)
- 当前调用：未启用
- 逻辑：与SetTacticalMode同样写战术模式，改变时打印日志；当前XML未使用。

### CheckAmmoLow

- 实现：[src/condition/auto_conditions.cpp:910](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L910)
- 当前调用：nav_tree.xml、resource_tree.xml
- 逻辑：bullets_remaining<ammo_threshold为SUCCESS，等于阈值FAILURE。节点本身不修改模式或兑换请求。

### CheckAttackCondition

- 实现：[src/condition/tactical_condition.cpp:51](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/tactical_condition.cpp#L51)
- 当前调用：tactical_tree.xml
- 逻辑：control_mode=MANUAL_CONTROL且manual_override_goal在enemy_fort_zone内才SUCCESS。home_health_threshold端口未参与当前tick；自动冲堡由另一个CheckBigEnergyActive分支负责。

### CheckAttackFortHealthExchangeNeeded

- 实现：[src/condition/resource_conditions.cpp:241](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L241)
- 当前调用：resource_tree.xml
- 逻辑：比赛中最后0..120秒、OFFENSIVE、RESPONSE、人在transform_zone[1]或[3]、未请求时SUCCESS并立刻requested_=true；离开时间窗复位。无低血条件；big_energy_status只用于日志，币不足也已经锁存。

### CheckBigEnergyActive

- 实现：[src/condition/auto_conditions.cpp:107](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L107)
- 当前调用：tactical_tree.xml
- 逻辑：仅game_status==4且剩余0..120秒内有效；发现big_energy_status==active_status（XML为1）即把成员energy_activated锁存true；离开时间窗清除。窗口内之后机关状态变化不解除锁存。

### CheckCanActivateEnergy

- 实现：[src/condition/resource_conditions.cpp:379](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L379)
- 当前调用：未启用
- 逻辑：直接读can_activate_energy返回条件结果；当前XML未使用。

### CheckCanFreeResurrect

- 实现：[src/condition/resource_conditions.cpp:336](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L336)
- 当前调用：resource_tree.xml
- 逻辑：直接读can_free_resurrect，真SUCCESS假FAILURE。

### CheckCapacitorCapacity

- 实现：[src/condition/change_stance_condition.cpp:421](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L421)
- 当前调用：stance_tree.xml
- 逻辑：读uint8 capacitor_capacity转float，greater>=、less<=。当前移动分支用<=30，与姿态能量energy_ratio是不同字段。

### CheckCoinRemaining

- 实现：[src/condition/resource_conditions.cpp:25](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L25)
- 当前调用：resource_tree.xml
- 逻辑：greater或其他非less字符串按coin>=threshold；less按coin<threshold。当前生效资源分支要求>=100。

### CheckCrossZoneTransition

- 实现：[src/condition/change_stance_condition.cpp:364](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L364)
- 当前调用：stance_tree.xml
- 逻辑：计算跨区但没有拿need_cross_zone作为返回门槛；实际current_in_tunnel或(in_transform_zone且through_tunnel)为SUCCESS。它依赖ROS轨迹检测产出的场景标志。

### CheckDefendCondition

- 实现：[src/condition/tactical_condition.cpp:18](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/tactical_condition.cpp#L18)
- 当前调用：未启用
- 逻辑：读home_health，低于home_health_threshold（默认1000）SUCCESS；读失败FAILURE。战术树防守分支被注释。

### CheckEnemyAreaRecentlyHurt

- 实现：[src/condition/change_stance_condition.cpp:257](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L257)
- 当前调用：stance_tree.xml
- 逻辑：只在enemy_defense_zone且health>0的掉血激活窗口，最后掉血起保持hold_seconds（XML5s）；离区/死亡/超时解除；超过1s没被tick先重建基线返回FAILURE，防历史掉血被误判为刚受击。

### CheckEnemyDefenseHealthDrop

- 实现：[src/condition/change_stance_condition.cpp:691](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L691)
- 当前调用：stance_tree.xml
- 逻辑：首次只记录基线；敌防守区内掉血开启response_active，之后每次掉血重置5秒计时，离区或稳定满5秒解除。没有长时间未tick重置血量基线的逻辑；实际优先于楼梯/手动姿态。

### CheckEnergyActive

- 实现：[src/condition/resource_conditions.cpp:354](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L354)
- 当前调用：未启用
- 逻辑：big_energy_status或small_energy_status任一为0或2就SUCCESS，其他FAILURE；应按协议数值解读，不能仅凭名字认定“已激活”。当前XML未使用。

### CheckEngagedSafeResponse

- 实现：[src/condition/resource_conditions.cpp:55](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L55)
- 当前调用：未启用
- 逻辑：首次建基线SUCCESS；掉血后可写exit_mode及exit_blackboard_key，冷却期间FAILURE，稳定满stable_seconds再SUCCESS并清exit_key。名称含Engaged但代码不读is_disengaged；当前XML未使用。

### CheckEngagedStatus

- 实现：[src/condition/change_stance_condition.cpp:196](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L196)
- 当前调用：stance_tree.xml
- 逻辑：engaged=!is_disengaged；与expected相同则SUCCESS。来自裁判脱战状态，不等同于target_valid。

### CheckGameTimeWindow

- 实现：[src/condition/auto_conditions.cpp:72](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L72)
- 当前调用：nav_tree.xml、tactical_tree.xml
- 逻辑：检查剩余秒数在[min,max]闭区间；require_game_started=true时还要求game_status==4。当前nav多处显式false，不能认为时间判断都保证比赛已开始。

### CheckHealth

- 实现：[src/condition/change_stance_condition.cpp:226](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L226)
- 当前调用：resource_tree.xml、stance_tree.xml
- 逻辑：读百分比health，greater为>=、less为<=。在复活树中less0等于health<=0，交战50边界两侧都满足但前面的攻击分支优先。

### CheckHeat

- 实现：[src/condition/change_stance_condition.cpp:35](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L35)
- 当前调用：stance_tree.xml
- 逻辑：current_heat与threshold按compareByMode比较；greater实际>=，less实际<=。当前热量分支为>=200。

### CheckHeroGuardActive

- 实现：[src/condition/auto_conditions.cpp:523](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L523)
- 当前调用：nav_tree.xml
- 逻辑：读hero_guard_active，为真写RESPONSE并SUCCESS，否则FAILURE；当前普通主线可用，状态主要由操作手G设置。

### CheckHighlandFallbackActive

- 实现：[src/condition/auto_conditions.cpp:671](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L671)
- 当前调用：nav_tree.xml
- 逻辑：直接读highland_fallback_active，决定是否接管到高地兜底导航。

### CheckInEnemyFortZone

- 实现：[src/condition/change_stance_condition.cpp:659](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L659)
- 当前调用：stance_tree.xml
- 逻辑：用current_pose测试enemy_fort_engage_zone圆，当前圆心(22,7.5)、半径0.4m。不同于手动冲堡判定的1m enemy_fort_zone。

### CheckInStairsZone

- 实现：[src/condition/auto_conditions.cpp:834](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L834)
- 当前调用：stance_tree.xml
- 逻辑：从current_pose取x/y，任意stairs_zone矩形包含则SUCCESS；不检查目标是否在楼梯。

### CheckInZone

- 实现：[src/condition/resource_conditions.cpp:293](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L293)
- 当前调用：resource_tree.xml
- 逻辑：将zone_name映射到己/敌防守、高地、己/敌前哨buff区、己/敌补给区，current_pose落区SUCCESS，未知字符串FAILURE。不使用导航目标位置。

### CheckManualOverride

- 实现：[src/condition/auto_conditions.cpp:721](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L721)
- 当前调用：nav_tree.xml
- 逻辑：control_mode==MANUAL_CONTROL才写current_mode=MANUAL并SUCCESS，否则FAILURE。不直接检查是否有新手动点。

### CheckManualStanceOverride

- 实现：[src/condition/change_stance_condition.cpp:755](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L755)
- 当前调用：stance_tree.xml
- 逻辑：要求manual_stance_override_active、指定姿态为强化4/5/6、energy_ratio不为BELOW_1且对应强化时间>0；配额耗尽会清override_active，能量不足只FAILURE。没有额外操作手覆盖倒计时。

### CheckNearEnemyOutpost

- 实现：[src/condition/gimbal_condition.cpp:39](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/gimbal_condition.cpp#L39)
- 当前调用：未启用
- 逻辑：若enemy_outpost_destroyed直接FAILURE，否则当前位置落enemy_outpost_watch_zone为SUCCESS；读取nav_goal但不用于判定。当前XML未使用。

### CheckNoAllyBelowStairs

- 实现：[src/condition/auto_conditions.cpp:874](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L874)
- 当前调用：未启用
- 逻辑：遍历allies_info，各队友位置落在任意stairs_lower_safe_zone则FAILURE；都没有则SUCCESS。不筛队友血量，当前XML未使用。

### CheckNormalExchangeCooldown

- 实现：[src/condition/resource_conditions.cpp:174](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L174)
- 当前调用：resource_tree.xml
- 逻辑：首次设很久前以立即放行；距上次放行>=cooldown_seconds（XML5）SUCCESS并马上记录当前时间，否则FAILURE。它计的是放行/请求间隔，不是兑换成功间隔。

### CheckOutpostAttackState

- 实现：[src/condition/auto_conditions.cpp:440](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L440)
- 当前调用：nav_tree.xml、stance_tree.xml
- 逻辑：state=auto_attack/manual_attack/retreat/enhanced_defend分别读取对应outpost_*布尔，真SUCCESS假FAILURE；未知state抛错。不自行推进前哨状态机。

### CheckOutpostLowHealthDefend

- 实现：[src/condition/change_stance_condition.cpp:114](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L114)
- 当前调用：stance_tree.xml
- 逻辑：进入RESPONSE+敌前哨目标上下文建立health基线，累计下降>=5个百分点触发本局一次5秒窗口；离开上下文清基线但已触发窗口按时钟结束；>=410秒附近重置本局标志。没有位置观察区要求，不检查强化配额。

### CheckOutpostRemained

- 实现：[src/condition/auto_conditions.cpp:261](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L261)
- 当前调用：未启用
- 逻辑：!enemy_outpost_destroyed时写current_mode=RESPONSE并SUCCESS，否则FAILURE。当前XML未使用。

### CheckOutpostSafeResponse

- 实现：[src/condition/auto_conditions.cpp:754](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L754)
- 当前调用：未启用
- 逻辑：首次建立血量基线；RESPONSE中掉血时写PATROL并进入冷却，连续stable_seconds无掉血解除；停打前哨则清冷却并FAILURE；写outpost_safe_cooldown_active。当前XML未使用，不参与新前哨状态机。

### CheckOutpostTarget

- 实现：[src/condition/change_stance_condition.cpp:65](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L65)
- 当前调用：gimbal_tree.xml、stance_tree.xml
- 逻辑：同时要求current_mode=RESPONSE、机器人在enemy_outpost_watch_zone、nav_goal距敌前哨固定导航点<=阈值；可选require_pitch_up。0.5m比较的是目标与固定点，不是机器人到目标距离。姿态实例要求抬头，云台实例不要求。

### CheckOwnFortIdle

- 实现：[src/condition/auto_conditions.cpp:973](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L973)
- 当前调用：nav_tree.xml
- 逻辑：fort_occupation_status==0返回SUCCESS，否则FAILURE；用于defend战术的己堡响应。

### CheckOwnOutpostAlive

- 实现：[src/condition/auto_conditions.cpp:696](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L696)
- 当前调用：未启用
- 逻辑：own_outpost_health>0时SUCCESS，否则FAILURE；当前XML未使用。

### CheckRemainingAmmoExchange

- 实现：[src/condition/resource_conditions.cpp:216](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L216)
- 当前调用：未启用
- 逻辑：remaining_ammo_exchange>0为SUCCESS，否则FAILURE；当前XML未使用。

### CheckRemoteExchangeCooldown

- 实现：[src/condition/resource_conditions.cpp:125](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/resource_conditions.cpp#L125)
- 当前调用：未启用
- 逻辑：按exchange_count_key成功计数上升更新冷却起点；冷却结束放行时也更新起点。初次可立即放行。当前通用远程分支被注释，生效冲堡买血不调用它。

### CheckRetreatCondition

- 实现：[src/condition/auto_conditions.cpp:23](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L23)
- 当前调用：nav_tree.xml
- 逻辑：若current_mode==RETREAT，health>=recovery_threshold才写PATROL并FAILURE，否则SUCCESS；非RETREAT时health<health_threshold则写RETREAT并SUCCESS，其他FAILURE。共享模式构成回滞，节点会修改黑板。

### CheckShouldEnhanceStance

- 实现：[src/condition/change_stance_condition.cpp:837](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L837)
- 当前调用：stance_tree.xml
- 逻辑：选择目标类的累计时长/配额，先查能量与min_remaining；force_if_available时立即SUCCESS。否则累计170秒触发被禁用，仅剩game_time_remaining<=60且remaining>=5。配额不足FAILURE，不消耗配额。

### CheckStanceCooldown

- 实现：[src/condition/change_stance_condition.cpp:451](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L451)
- 当前调用：未启用
- 逻辑：读取ChangeStance共享static last_change_time_，距上次改变请求>=cooldown才SUCCESS，初始视为无穷大。当前XML中的调用被注释。

### CheckStanceEffectLimit

- 实现：[src/condition/change_stance_condition.cpp:483](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L483)
- 当前调用：未启用
- 逻辑：target_stance转大写后取attack/defend/move_accumulated_time，累计<max_time_sec才SUCCESS；未知姿态返回SUCCESS。当前XML未使用。

### CheckStanceRefreshRequired

- 实现：[src/condition/change_stance_condition.cpp:534](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L534)
- 当前调用：未启用
- 逻辑：旧逻辑：current_stance变化就重置steady_clock并FAILURE；连续保持>=max_hold_seconds，输出一个临时反向姿态字符串（DEFEND→ATTACK，其他→DEFEND）并SUCCESS。自身不写desired_stance，当前XML未使用。

### CheckTacticalModeCondition

- 实现：[src/condition/auto_conditions.cpp:939](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L939)
- 当前调用：gimbal_tree.xml、nav_tree.xml、stance_tree.xml
- 逻辑：attack→OFFENSIVE、defend→DEFENSIVE，其他字符串映射BALANCED；比较tactical_mode返回SUCCESS/FAILURE。它不是NavMode判断。

### CheckTargetArmorId

- 实现：[src/condition/auto_conditions.cpp:233](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L233)
- 当前调用：stance_tree.xml
- 逻辑：target_valid为真且target_armor_id等于target_id才SUCCESS；姿态树楼梯分支用2。

### CheckTargetDistance

- 实现：[src/condition/change_stance_condition.cpp:325](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L325)
- 当前调用：未启用
- 逻辑：仅current_mode=TRACING才计算机器人与目标XY距离并比较阈值；否则FAILURE。未额外查target_valid，当前XML未使用。

### CheckTargetLocked

- 实现：[src/condition/auto_conditions.cpp:151](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L151)
- 当前调用：nav_tree.xml
- 逻辑：机器人与目标必须同属战术tracking_areas中的一个区域；有效目标通过，区域内短暂丢失容忍1秒。工程区armor_id==3或敌补给区的有效目标禁止，写not_aim_enemy。改变current_mode为TRACING的代码已注释。函数static失锁计时跨实例共享。

### CheckTargetVisible

- 实现：[src/condition/gimbal_condition.cpp:19](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/gimbal_condition.cpp#L19)
- 当前调用：未启用
- 逻辑：只读target_valid返回SUCCESS/FAILURE，声明的target_pose和gimbal_yaw端口未参与判定；当前XML未使用。

### CheckTunnelDeformation

- 实现：[src/condition/change_stance_condition.cpp:604](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/change_stance_condition.cpp#L604)
- 当前调用：stance_tree.xml
- 逻辑：每轮更新desired_lifter_pos、tunnel_prepare_active和tunnel_ready；洞内或变形区且计划过洞就降至BOTTOM，否则TOP；ready还要求实际BOTTOM及下位机yaw对齐反馈，离开准备场景清yaw标志。始终SUCCESS。

### ControlThroughTunnel

- 实现：[src/action/auto_actions.cpp:596](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L596)
- 当前调用：未启用
- 逻辑：旧Stateful动作：访问/controller_server参数服务，保存FollowPath.use_small_gyro_mode与FollowPath.enable_yaw_opt，再设false/true；through_tunnel清除时恢复并SUCCESS。期间读yaw/升降状态并RUNNING；onHalted为空，没有恢复代码。当前XML未使用，不能当成现行过洞控制。

### DescendStairsAction

- 实现：[src/action/auto_actions.cpp:444](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L444)
- 当前调用：未启用
- 逻辑：onStart记录ROS时间并RUNNING；运行时离开stairs_zone或超过timeout（默认5s）写零cmd_vel并SUCCESS，否则写linear.y（默认2m/s）与angular.z并RUNNING；halt清零。仅写黑板，当前XML未使用。

### EmergencyStop

- 实现：[src/action/auto_actions.cpp:763](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L763)
- 当前调用：未启用
- 逻辑：检测过洞场景升降TOP→BOTTOM；变形反馈<95持续>5s锁存失败，>=98或离开场景解除。失败时将当前位置写nav_goal并SUCCESS，否则FAILURE；没有直接发零速度。enable_combat_stop端口未用于tick判定。当前XML未使用。

### NavigateToPoseAction

- 实现：[include/bt_manager/action/nav_action.hpp:13](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/include/bt_manager/action/nav_action.hpp#L13)
- 当前调用：nav_tree.xml
- 逻辑：MapsToPoseAction别名，定义在nav_action.hpp。把nav_goal发给navigate_to_pose，map系、单位四元数；目标变化>1cm时更新goal。PATROL耗时>30s选下一点；取消/失败返回FAILURE，halt调用Nav2基类取消。实际运行状态与成功完成由Nav2 action基类处理。

### RequestRemoteAmmoExchangeAction

- 实现：[src/action/resource_actions.cpp:86](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/resource_actions.cpp#L86)
- 当前调用：未启用
- 逻辑：写remote_ammo_request=uint8(success_count+1)并SUCCESS，不等待裁判确认。当前XML未使用。

### RequestRemoteHealthExchangeAction

- 实现：[src/action/resource_actions.cpp:112](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/resource_actions.cpp#L112)
- 当前调用：resource_tree.xml
- 逻辑：写remote_health_request=uint8(remote_health_exchange_count+1)并SUCCESS，不直接改health、不等待反馈。当前用于冲堡买血。

### RequestReviveAction

- 实现：[src/action/resource_actions.cpp:21](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/resource_actions.cpp#L21)
- 当前调用：resource_tree.xml
- 逻辑：free首次检查can_free_resurrect后写revive_request=1；instant检查次数上限与金币后写remote_revive_request=1并递增本地请求次数；onStart返回RUNNING，下一tick或halt清两个请求。当前仅free实例启用。

### SelectPatrolPoint

- 实现：[src/action/auto_actions.cpp:263](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L263)
- 当前调用：nav_tree.xml
- 逻辑：按tactical_mode和patrol_branch找点表，共享patrol_index取点后立即递增取模。写AUTO、PATROL、patrol_branch和nav_goal，SUCCESS；空表FAILURE；分支越界回退0。

### SetCoordinate

- 实现：[src/action/auto_actions.cpp:23](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L23)
- 当前调用：nav_tree.xml
- 逻辑：读取goal整数，越界FAILURE；合法则nav_points[idx]写nav_goal并SUCCESS。只设置点，不写current_mode、不发送导航。函数static last_goal_index只用于日志去重。

### SetEnemyOutpostDestroyed

- 实现：[src/condition/auto_conditions.cpp:482](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L482)
- 当前调用：未启用
- 逻辑：写指定停打标志；值发生变化才SUCCESS，可选exit_outpost_mode在设true时写PATROL；未改变返回FAILURE。当前XML未使用。

### SetGimbalPose

- 实现：[src/action/gimbal_action.cpp:70](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/gimbal_action.cpp#L70)
- 当前调用：gimbal_tree.xml
- 逻辑：mode必填，值1写PitchPos::DOWN，其他值写UP，SUCCESS。前哨分支用0、普通分支用1。

### SetGimbalPoseByAreaAction

- 实现：[src/action/gimbal_action.cpp:94](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/gimbal_action.cpp#L94)
- 当前调用：gimbal_tree.xml
- 逻辑：位置按楼梯→己前哨→敌防守→己防守→高地匹配，用tactical_area_gimbal_map选扫描范围并use_limited_scan=true；区外[-180,180]且false。最终总是写pitch DOWN并SUCCESS。

### SetGyroState

- 实现：[src/action/change_stance_action.cpp:100](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/change_stance_action.cpp#L100)
- 当前调用：stance_tree.xml
- 逻辑：写use_gyro_mode和gyro_vel；超过200发的估算发射量触发按时间相位正反转，频率由0.1增到0.2Hz；random_speed=true另按yaw正弦调幅。不是只有random_speed打开才反转；change_speed_duration未参与当前输出计算。

### SetHeroGuardActive

- 实现：[src/condition/auto_conditions.cpp:555](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L555)
- 当前调用：未启用
- 逻辑：按active写hero_guard_active，可选关闭时写PATROL；改变与否均SUCCESS。自动时间窗XML被注释，当前未使用。

### SetManualOverrideGoal

- 实现：[src/action/auto_actions.cpp:182](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L182)
- 当前调用：nav_tree.xml
- 逻辑：每tick写manual_override_goal到nav_goal并写MANUAL；目标变化>1cm重置计时。总耗时>=60s或到0.5m内持续10s（敌防守区目标30s）后写AUTO/PATROL并FAILURE，否则SUCCESS。不等待NavigateToPoseAction成功回调。

### SetNavMode

- 实现：[src/action/auto_actions.cpp:62](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L62)
- 当前调用：nav_tree.xml
- 逻辑：把patrol/tracing/retreat/response/manual解析为NavMode写current_mode，SUCCESS；缺失或未知值抛RuntimeError。

### SetStairsPosition

- 实现：[src/action/auto_actions.cpp:415](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L415)
- 当前调用：未启用
- 逻辑：将固定点(9.5,1.0)写nav_goal并SUCCESS。当前XML未使用。

### SetTacticalMode

- 实现：[src/action/tactical_action.cpp:69](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/tactical_action.cpp#L69)
- 当前调用：tactical_tree.xml
- 逻辑：attack/defend映射OFFENSIVE/DEFENSIVE，其余BALANCED，写tactical_mode并SUCCESS；当前战术树使用。

### SetTargetCoordinate

- 实现：[src/action/auto_actions.cpp:104](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L104)
- 当前调用：未启用
- 逻辑：用目标指向机器人的单位向量，在目标前留tracing_dist距离；两点几乎重合则保持当前位置；新旧目标差<0.3m跳过更新，否则写nav_goal，均SUCCESS。日志/注释0.5m与代码0.3m不一致；当前追击XML被注释。

### TrackTargetAction

- 实现：[src/action/gimbal_action.cpp:17](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/gimbal_action.cpp#L17)
- 当前调用：未启用
- 逻辑：目标无效FAILURE；有效时保持RUNNING，onRunning按目标相对机器人atan2算绝对yaw，写扫描范围yaw±15度。未执行被注释的TF航向转换，也没在本节点设置use_limited_scan；halt为空。当前XML未使用。

### TunnelGyroAlignAction

- 实现：[src/action/change_stance_action.cpp:153](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/change_stance_action.cpp#L153)
- 当前调用：stance_tree.xml
- 逻辑：关闭gyro，首次按隧道配置和当前区域选固定/反向角度；写对齐请求与角度并持续RUNNING。reuse_existing_target直接用黑板旧角度；halt清对齐请求并重置实例选择。实际对齐闭环交给下位机。

### TunnelTimeoutBackoutAction

- 实现：[src/action/recovery_actions.cpp:27](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/recovery_actions.cpp#L27)
- 当前调用：recovery_tree.xml
- 逻辑：进入隧道15秒前FAILURE但保留成员计时，让普通导航继续；超时用该隧道固定世界方向速度并RUNNING抢占；退出隧道SUCCESS，连续脱困>10秒FAILURE并清状态；halt清速度及标志。处于同一隧道内可重新开始计时。

### UpdateHighlandFallbackState

- 实现：[src/condition/auto_conditions.cpp:595](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L595)
- 当前调用：nav_tree.xml
- 逻辑：赛前/新局重置；比赛中先记录是否进入highland_zone，再检查未上过且剩余<=340秒时锁存highland_fallback_active。锁存后不再因位置变化解除。每轮SUCCESS，实际启用。

### UpdateOutpostAttackState

- 实现：[src/condition/auto_conditions.cpp:305](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/condition/auto_conditions.cpp#L305)
- 当前调用：nav_tree.xml
- 逻辑：每轮推进WAITING/AUTO_ATTACK/RETREAT/DONE；开赛开始自动打前哨，health<=50进入撤退并计数，最初5秒置强化防御；health>=90且5秒结束后按前哨血量/停打标志/3次上限决定继续或DONE。输出四个outpost_*布尔与retreat_count，始终SUCCESS。赛前或新局重置。

### UpdateStanceDuration

- 实现：[src/action/change_stance_action.cpp:315](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/change_stance_action.cpp#L315)
- 当前调用：stance_tree.xml
- 逻辑：用比赛剩余时间下降量累计三类姿态时间，只接受1..5秒增量；强化态计入同类普通桶。首tick/非比赛有效范围/时间跳变跳过。不会本地递减强化剩余时间。

### Wait

- 实现：[src/action/auto_actions.cpp:348](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/src/action/auto_actions.cpp#L348)
- 当前调用：nav_tree.xml
- 逻辑：StatefulActionNode；onStart从当前patrol_index取duration_ms，为0则用milliseconds端口，记录system_clock并RUNNING；经过等待时间SUCCESS；halt为空。由于选点已递增索引，取到的是下一索引时长。

## 附录 C：实际生效 XML（已移除注释）

以下由XML解析器生成，保留端口值和编排顺序。用于区分活跃分支与历史注释，不是新增行为树配置。

### [nav_tree.xml](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/tree/nav_tree.xml)

```xml
<root main_tree_to_execute="MainTree">
  <include path="recovery_tree.xml" />
  <BehaviorTree ID="MainTree">
    <ReactiveSequence name="MainReactiveSequence">
      <ForceSuccess>
        <CheckTargetLocked name="CheckEarlyTargetLocked" branch="EarlyTargetAttack" />
      </ForceSuccess>
      <ForceSuccess>
        <UpdateOutpostAttackState name="UpdateOutpostAttackState" retreat_health_threshold="50" recovery_health_threshold="90" enhanced_defend_seconds="5.0" max_retreat_count="3" branch="OutpostAttackState" />
      </ForceSuccess>
      <ForceSuccess>
        <UpdateHighlandFallbackState name="UpdateHighlandFallbackState" cutoff_remaining="340" branch="HighlandFallbackState" />
      </ForceSuccess>
      <ReactiveFallback name="NavPriorityRoot">
        <SubTree ID="TunnelRecoverySubTree" __shared_blackboard="true" __autoremap="true" />
        <ReactiveSequence name="Priority0OutpostHealthRecovery">
          <CheckOutpostAttackState name="CheckOutpostRetreatActive" state="retreat" branch="Priority0OutpostHealthRecovery" />
          <SetNavMode name="SetOutpostHealthRetreatNavMode" mode="retreat" />
          <SetCoordinate name="SetOutpostHealthHomeGoal" goal="0" />
          <NavigateToPoseAction name="NavigateOutpostHealthHome" />
        </ReactiveSequence>
        <ReactiveSequence name="HighlandFallbackLine">
          <CheckHighlandFallbackActive name="CheckHighlandFallbackActive" branch="HighlandFallbackLine" />
          <ForceSuccess>
            <ReactiveFallback name="HighlandFallbackPriority">
              <ReactiveSequence name="FallbackManualOverride">
                <CheckManualOverride name="CheckFallbackManualOverride" branch="FallbackManualOverride" />
                <ReactiveFallback name="FallbackManualGoalSelector">
                  <ReactiveSequence name="FallbackManualAttackFortResponse">
                    <CheckTacticalModeCondition name="CheckFallbackManualAttackMode" mode="attack" branch="FallbackManualAttackFortResponse" />
                    <SetCoordinate name="SetFallbackManualEnemyFortGoal" goal="4" />
                    <ForceSuccess>
                      <NavigateToPoseAction name="NavigateFallbackManualEnemyFort" />
                    </ForceSuccess>
                  </ReactiveSequence>
                  <ReactiveSequence name="FallbackManualPointResponse">
                    <SetManualOverrideGoal name="SetFallbackManualOverrideGoal" wait_duration_s="10.0" goal_radius="0.5" fallback_timeout_s="60.0" />
                    <ForceSuccess>
                      <NavigateToPoseAction name="NavigateFallbackManualOverrideGoal" />
                    </ForceSuccess>
                  </ReactiveSequence>
                </ReactiveFallback>
              </ReactiveSequence>
              <ReactiveSequence name="FallbackHealthRecovery">
                <CheckRetreatCondition name="CheckFallbackHealthRecoveryCondition" health_threshold="40" recovery_threshold="90" branch="FallbackHealthRecovery" />
                <SetNavMode name="SetFallbackHealthRetreatNavMode" mode="retreat" />
                <SetCoordinate name="SetFallbackHealthHomeGoal" goal="0" />
                <ForceSuccess>
                  <NavigateToPoseAction name="NavigateFallbackHealthHome" />
                </ForceSuccess>
              </ReactiveSequence>
              <ReactiveSequence name="FallbackAmmoSupply">
                <CheckAmmoLow ammo_threshold="50" branch="FallbackAmmoSupply" />
                <SetNavMode name="SetFallbackAmmoRetreatNavMode" mode="retreat" />
                <SetCoordinate name="SetFallbackAmmoHomeGoal" goal="0" />
                <ForceSuccess>
                  <NavigateToPoseAction name="NavigateFallbackAmmoHome" />
                </ForceSuccess>
              </ReactiveSequence>
              <ReactiveSequence name="Priority5TrackPatrol">
                <ReactiveFallback name="PatrolSelector">
                  <Sequence name="PatrolByTacticalMode">
                    <CheckGameTimeWindow name="CheckPatrolNormalWindow" min_remaining="360" max_remaining="420" require_game_started="false" branch="Priority5TrackPatrol" />
                    <SelectPatrolPoint name="SelectPatrolPoint" patrol_branch="3" />
                    <NavigateToPoseAction name="NavigatePatrolPoint" />
                    <Wait name="WaitAtPatrolPoint" />
                  </Sequence>
                  <Sequence name="PatrolByTacticalMode">
                    <CheckGameTimeWindow name="CheckPatrolAttackWindow" min_remaining="0" max_remaining="360" require_game_started="false" branch="Priority5TrackPatrol" />
                    <SelectPatrolPoint name="SelectPatrolPoint" patrol_branch="3" />
                    <NavigateToPoseAction name="NavigatePatrolPoint" />
                    <Wait name="WaitAtPatrolPoint" />
                  </Sequence>
                </ReactiveFallback>
              </ReactiveSequence>
            </ReactiveFallback>
          </ForceSuccess>
        </ReactiveSequence>
        <ReactiveSequence name="Priority0ManualOverride">
          <CheckManualOverride name="CheckManualOverride" branch="Priority0ManualOverride" />
          <ReactiveFallback name="ManualGoalSelector">
            <ReactiveSequence name="ManualAttackFortResponse">
              <CheckTacticalModeCondition name="CheckManualAttackMode" mode="attack" branch="ManualAttackFortResponse" />
              <SetCoordinate name="SetManualEnemyFortGoal" goal="4" />
              <NavigateToPoseAction name="NavigateManualEnemyFort" />
            </ReactiveSequence>
            <ReactiveSequence name="ManualPointResponse">
              <SetManualOverrideGoal name="SetManualOverrideGoal" wait_duration_s="10.0" goal_radius="0.5" fallback_timeout_s="60.0" />
              <NavigateToPoseAction name="NavigateManualOverrideGoal" />
            </ReactiveSequence>
          </ReactiveFallback>
        </ReactiveSequence>
        <ReactiveSequence name="Priority1AutoOutpostAttack">
          <CheckGameTimeWindow name="CheckAutoOutpostAttackWindow" min_remaining="0" max_remaining="420" require_game_started="false" branch="Priority1AutoOutpostAttack" />
          <CheckOutpostAttackState name="CheckAutoOutpostAttackActive" state="auto_attack" branch="Priority1AutoOutpostAttack" />
          <CheckTacticalModeCondition name="CheckAutoOutpostStrategyNormalMode" mode="normal" branch="Priority1AutoOutpostAttack" />
          <SetNavMode name="SetAutoOutpostResponseNavMode" mode="response" />
          <SetCoordinate name="SetAutoEnemyOutpostGoal" goal="2" />
          <NavigateToPoseAction name="NavigateAutoEnemyOutpost" />
        </ReactiveSequence>
        <ReactiveSequence name="Priority1AttackEnemyFortAfter2Min">
          <CheckTacticalModeCondition name="CheckAttackEnemyFortTacticalMode" mode="attack" branch="Priority1AttackEnemyFortAfter2Min" />
          <SetNavMode name="SetAttackEnemyFortNavMode" mode="response" />
          <SetCoordinate name="SetAttackEnemyFortGoal" goal="4" />
          <NavigateToPoseAction name="NavigateAttackEnemyFort" />
        </ReactiveSequence>
        <ReactiveSequence name="Priority2MidSupplyWindow">
          <CheckGameTimeWindow name="CheckMidSupplyWindow" min_remaining="150" max_remaining="180" require_game_started="false" branch="Priority2MidSupplyWindow" />
          <ReactiveFallback name="MidSupplySelector">
            <ReactiveSequence name="MidHealthSupply">
              <CheckRetreatCondition name="CheckMidHealthSupplyCondition" health_threshold="50" recovery_threshold="90" branch="MidHealthSupply" />
              <SetNavMode name="SetMidHealthRetreatNavMode" mode="retreat" />
              <SetCoordinate name="SetMidHealthHomeGoal" goal="0" />
              <NavigateToPoseAction name="NavigateMidHealthHome" />
            </ReactiveSequence>
            <ReactiveSequence name="MidAmmoSupply">
              <CheckAmmoLow ammo_threshold="100" branch="MidAmmoSupply" />
              <ReactiveFallback name="MidAmmoSupplyZoneSelector">
                <ReactiveSequence name="MidOwnDefenseHomeSupply">
                  <SetNavMode name="SetMidAmmoRetreatNavMode" mode="retreat" />
                  <SetCoordinate name="SetMidOwnDefenseSupplyHomeGoal" goal="0" />
                  <NavigateToPoseAction name="NavigateMidOwnDefenseSupplyHome" />
                </ReactiveSequence>
              </ReactiveFallback>
            </ReactiveSequence>
          </ReactiveFallback>
        </ReactiveSequence>
        <ReactiveSequence name="Priority3GlobalResourceAndEarlySpecial">
          <ReactiveFallback name="GlobalResourceAndEarlySpecialSelector">
            <ReactiveSequence name="GlobalHealthRecovery">
              <CheckRetreatCondition name="CheckGlobalHealthRecoveryCondition" health_threshold="50" recovery_threshold="90" branch="GlobalHealthRecovery" />
              <SetNavMode name="SetGlobalHealthRetreatNavMode" mode="retreat" />
              <SetCoordinate name="SetGlobalHealthHomeGoal" goal="0" />
              <NavigateToPoseAction name="NavigateGlobalHealthHome" />
            </ReactiveSequence>
            <ReactiveSequence name="GlobalAmmoSupply">
              <CheckAmmoLow ammo_threshold="50" branch="GlobalAmmoSupply" />
              <ReactiveFallback name="GlobalAmmoSupplyZoneSelector">
                <ReactiveSequence name="GlobalHomeAmmoSupply">
                  <SetNavMode name="SetGlobalAmmoRetreatNavMode" mode="retreat" />
                  <SetCoordinate name="SetGlobalAmmoHomeGoal" goal="0" />
                  <NavigateToPoseAction name="NavigateGlobalAmmoHome" />
                </ReactiveSequence>
              </ReactiveFallback>
            </ReactiveSequence>
            <ReactiveSequence name="NormalHeroGuardResponse">
              <CheckHeroGuardActive name="CheckHeroGuardActive" branch="NormalHeroGuardResponse" />
              <SetCoordinate name="SetHeroGuardCoordinate" goal="6" />
              <ForceSuccess>
                <NavigateToPoseAction name="NavigateHeroGuard" />
              </ForceSuccess>
            </ReactiveSequence>
            <ReactiveSequence name="EarlyGameSpecialResponse">
              <CheckGameTimeWindow name="CheckEarlyGameSpecialWindow" min_remaining="0" max_remaining="420" require_game_started="false" branch="EarlyGameSpecialResponse" />
              <ReactiveFallback name="EarlyGameSpecialSelector">
                <ReactiveSequence name="AutoNormalOutpostResponse">
                  <CheckTacticalModeCondition name="CheckAutoOutpostNormalMode" mode="normal" branch="AutoNormalOutpostResponse" />
                  <CheckOutpostAttackState name="CheckManualOutpostAttackActive" state="manual_attack" branch="AutoNormalOutpostResponse" />
                  <SetNavMode name="SetEarlyOutpostResponseNavMode" mode="response" />
                  <SetCoordinate name="SetEarlyEnemyOutpostGoal" goal="2" />
                  <NavigateToPoseAction name="NavigateEarlyEnemyOutpost" />
                </ReactiveSequence>
                <ReactiveSequence name="EarlyDefendFortResponse">
                  <CheckTacticalModeCondition name="CheckEarlyDefendMode" mode="defend" branch="EarlyDefendFortResponse" />
                  <CheckOwnFortIdle name="CheckEarlyOwnFortIdle" branch="EarlyDefendFortResponse" />
                  <SetNavMode name="SetEarlyFortResponseNavMode" mode="response" />
                  <SetCoordinate name="SetEarlyOwnFortGoal" goal="3" />
                  <NavigateToPoseAction name="NavigateEarlyOwnFort" />
                </ReactiveSequence>
              </ReactiveFallback>
            </ReactiveSequence>
          </ReactiveFallback>
        </ReactiveSequence>
        <ReactiveSequence name="Priority5TrackPatrol">
          <ReactiveFallback name="PatrolSelector">
            <Sequence name="PatrolByTacticalMode">
              <CheckGameTimeWindow name="CheckPatrolNormalWindow" min_remaining="301" max_remaining="390" require_game_started="false" branch="Priority5TrackPatrol" />
              <SelectPatrolPoint name="SelectPatrolPoint" patrol_branch="0" />
              <NavigateToPoseAction name="NavigatePatrolPoint" />
              <Wait name="WaitAtPatrolPoint" />
            </Sequence>
            <Sequence name="PatrolByTacticalMode">
              <CheckGameTimeWindow name="CheckPatrolAttackWindow" min_remaining="0" max_remaining="300" require_game_started="false" branch="Priority5TrackPatrol" />
              <SelectPatrolPoint name="SelectPatrolPoint" patrol_branch="3" />
              <NavigateToPoseAction name="NavigatePatrolPoint" />
              <Wait name="WaitAtPatrolPoint" />
            </Sequence>
          </ReactiveFallback>
        </ReactiveSequence>
      </ReactiveFallback>
    </ReactiveSequence>
  </BehaviorTree>
</root>
```

### [stance_tree.xml](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/tree/stance_tree.xml)

```xml
<root main_tree_to_execute="StanceTree">
  <BehaviorTree ID="StanceTree">
    <ReactiveSequence name="StanceTreeRoot">
      <CheckTunnelDeformation />
      <UpdateStanceDuration />
      <ReactiveFallback name="StancePriorityRoot">
        <ReactiveSequence name="ManualAttackTunnelDefendAlignBranch">
          <CheckTacticalModeCondition mode="attack" branch="ManualAttackTunnelDefendAlignBranch" />
          <CheckCrossZoneTransition branch="ManualAttackTunnelDefendAlignBranch" />
          <ChangeStance name="ChangeStanceManualAttackTunnelDefend" stance="DEFEND" />
          <TunnelGyroAlignAction branch="ManualAttackTunnelDefendAlignBranch" />
        </ReactiveSequence>
        <ReactiveSequence name="MoveStanceNoGyroBranch">
          <CheckCrossZoneTransition branch="MoveStanceNoGyroBranch" />
          <ChangeStance name="ChangeStanceMoveNoGyro" stance="MOVE" />
          <TunnelGyroAlignAction branch="MoveStanceNoGyroBranch" />
        </ReactiveSequence>
        <ReactiveSequence name="EnemyDefenseDamageDefendBranch">
          <CheckEnemyDefenseHealthDrop stable_seconds="5.0" branch="EnemyDefenseDamageDefendBranch" />
          <CheckShouldEnhanceStance target_stance="DEFEND" min_remaining_sec="1" force_if_available="true" branch="EnemyDefenseDamage_Enhanced" />
          <ChangeStance name="ChangeStanceEnemyDefenseDamageEnhancedDefend" stance="ENHANCED_DEFEND" />
        </ReactiveSequence>
        <ReactiveSequence name="StairsTargetEnhancedAttackBranch">
          <CheckTargetArmorId target_id="2" branch="StairsTargetEnhancedAttackBranch" />
          <CheckInStairsZone branch="StairsTargetEnhancedAttackBranch" />
          <CheckShouldEnhanceStance target_stance="ATTACK" min_remaining_sec="1" force_if_available="true" branch="StairsTarget_EnhancedAttack" />
          <ChangeStance name="ChangeStanceStairsTargetEnhancedAttack" stance="ENHANCED_ATTACK" />
        </ReactiveSequence>
        <Sequence name="ManualEnhancedStanceBranch">
          <CheckManualStanceOverride branch="ManualEnhancedStanceBranch" />
          <ApplyManualStanceOverride name="ApplyManualEnhancedStance" />
        </Sequence>
        <ReactiveSequence name="OutpostEnhancedDefendBranch">
          <Fallback name="OutpostEnhancedDefendTriggerSelector">
            <CheckOutpostAttackState name="CheckOutpostRetreatEnhancedDefendActive" state="enhanced_defend" branch="OutpostEnhancedDefendBranch" />
            <CheckOutpostLowHealthDefend name="CheckOutpostLowHealthDefend" health_drop_threshold="5" hold_seconds="5.0" goal_distance_threshold="0.5" branch="OutpostEnhancedDefendBranch" />
          </Fallback>
          <ChangeStance name="ChangeStanceOutpostRetreatEnhancedDefend" stance="ENHANCED_DEFEND" />
        </ReactiveSequence>
        <ReactiveSequence name="EnemyAreaHurtEnhancedDefendBranch">
          <CheckEnemyAreaRecentlyHurt hold_seconds="5.0" branch="EnemyAreaHurtEnhancedDefendBranch" />
          <CheckShouldEnhanceStance target_stance="DEFEND" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" force_if_available="true" branch="EnemyAreaHurt_EnhancedDefend" />
          <ReactiveFallback name="EnemyAreaHurtContextSelector">
            <Sequence name="ArrivedEnemyFortHurtEnhancedDefend">
              <CheckTacticalModeCondition mode="attack" branch="ArrivedEnemyFortHurtEnhancedDefend" />
              <CheckInEnemyFortZone branch="ArrivedEnemyFortHurtEnhancedDefend" />
              <SetGyroState use_gyro="true" gyro_vel="80.0" random_speed="false" />
              <ChangeStance name="ChangeStanceArrivedEnemyFortHurtEnhancedDefend" stance="ENHANCED_DEFEND" />
            </Sequence>
            <Sequence name="NonAttackEnemyAreaHurtEnhancedDefend">
              <Inverter>
                <CheckTacticalModeCondition mode="attack" branch="NonAttackEnemyAreaHurtEnhancedDefend" />
              </Inverter>
              <SetGyroState use_gyro="true" gyro_vel="80.0" random_speed="false" />
              <ChangeStance name="ChangeStanceEnemyAreaHurtEnhancedDefend" stance="ENHANCED_DEFEND" />
            </Sequence>
          </ReactiveFallback>
        </ReactiveSequence>
        <ReactiveSequence name="AttackFortDefendGyroBranch">
          <CheckTacticalModeCondition mode="attack" branch="AttackFortDefendGyroBranch" />
          <ReactiveFallback name="EnemyFortStanceSelector">
            <Sequence name="ArrivedEnemyFortDefendGyro">
              <CheckInEnemyFortZone branch="ArrivedEnemyFortDefendGyro" />
              <SetGyroState use_gyro="true" gyro_vel="80.0" random_speed="false" />
              <Fallback name="FortDefendStanceSelector">
                <Sequence name="TryEnhancedDefend">
                  <CheckShouldEnhanceStance target_stance="DEFEND" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="FortDefend_Enhanced" />
                  <ChangeStance name="ChangeStanceArrivedEnemyFortEnhancedDefend" stance="ENHANCED_DEFEND" />
                </Sequence>
                <ChangeStance name="ChangeStanceArrivedEnemyFortDefend" stance="DEFEND" />
              </Fallback>
            </Sequence>
            <Sequence name="ApproachEnemyFortMoveZeroGyro">
              <Inverter>
                <CheckInEnemyFortZone branch="ApproachEnemyFortMoveZeroGyro" />
              </Inverter>
              <SetGyroState use_gyro="false" gyro_vel="0.0" random_speed="false" />
              <Fallback name="FortMoveStanceSelector">
                <Sequence name="TryEnhancedMove">
                  <CheckShouldEnhanceStance target_stance="MOVE" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="FortMove_Enhanced" />
                  <ChangeStance name="ChangeStanceApproachEnemyFortEnhancedMove" stance="ENHANCED_MOVE" />
                </Sequence>
                <ChangeStance name="ChangeStanceApproachEnemyFortMove" stance="MOVE" />
              </Fallback>
              <TunnelGyroAlignAction branch="ApproachEnemyFortMoveZeroGyro" reuse_existing_target="true" />
            </Sequence>
          </ReactiveFallback>
        </ReactiveSequence>
        <ReactiveFallback name="AbsoluteAttackBranch">
          <Sequence name="OutpostEnhancedAttackBranch">
            <CheckOutpostTarget goal_distance_threshold="0.5" require_pitch_up="true" branch="OutpostEnhancedAttackBranch" />
            <SetGyroState use_gyro="true" gyro_vel="40.0" random_speed="false" />
            <Fallback name="OutpostAttackStanceSelector">
              <Sequence name="TryOutpostEnhancedAttack">
                <CheckEngagedStatus expected="true" branch="OutpostAttack_Engaged" />
                <CheckShouldEnhanceStance target_stance="ATTACK" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" force_if_available="true" branch="OutpostAttack_Enhanced" />
                <ChangeStance name="ChangeStanceOutpostEnhancedAttack" stance="ENHANCED_ATTACK" />
              </Sequence>
              <ChangeStance name="ChangeStanceOutpostAttack" stance="ATTACK" />
            </Fallback>
          </Sequence>
          <Sequence name="HeatAttackBranch">
            <CheckHeat threshold="200" mode="greater" branch="HeatAttackBranch" />
            <SetGyroState use_gyro="true" gyro_vel="40.0" random_speed="false" />
            <Fallback name="AbsoluteAttackStanceSelector">
              <Sequence name="TryEnhancedAttack">
                <CheckShouldEnhanceStance target_stance="ATTACK" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="AbsoluteAttack_Enhanced" />
                <ChangeStance name="ChangeStanceAbsoluteEnhancedAttack" stance="ENHANCED_ATTACK" />
              </Sequence>
              <ChangeStance name="ChangeStanceAbsoluteAttack" stance="ATTACK" />
            </Fallback>
          </Sequence>
        </ReactiveFallback>
        <Sequence name="CombatAttackBranch">
          <CheckEngagedStatus expected="true" branch="CombatAttackBranch" />
          <CheckHealth threshold="50" mode="greater" branch="CombatAttackBranch" />
          <SetGyroState use_gyro="true" gyro_vel="80.0" random_speed="false" />
          <Fallback name="CombatAttackStanceSelector">
            <Sequence name="TryEnhancedAttack">
              <CheckShouldEnhanceStance target_stance="ATTACK" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="CombatAttack_Enhanced" />
              <ChangeStance name="ChangeStanceCombatEnhancedAttack" stance="ENHANCED_ATTACK" />
            </Sequence>
            <ChangeStance name="ChangeStanceCombatAttack" stance="ATTACK" />
          </Fallback>
        </Sequence>
        <Sequence name="DefendStanceBranch">
          <CheckEngagedStatus expected="true" branch="DefendStanceBranch" />
          <CheckHealth threshold="50" mode="less" branch="DefendStanceBranch" />
          <SetGyroState use_gyro="true" gyro_vel="80.0" random_speed="false" />
          <Fallback name="DefendStanceSelector">
            <Sequence name="TryEnhancedDefend">
              <CheckShouldEnhanceStance target_stance="DEFEND" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="Defend_Enhanced" />
              <ChangeStance name="ChangeStanceEnhancedDefend" stance="ENHANCED_DEFEND" />
            </Sequence>
            <ChangeStance name="ChangeStanceDefend" stance="DEFEND" />
          </Fallback>
        </Sequence>
        <Sequence name="MoveStanceGyroBranch">
          <Fallback name="MoveGyroConditions">
            <CheckCapacitorCapacity threshold="30" mode="less" branch="MoveStanceGyroBranch" />
            <CheckEngagedStatus expected="false" branch="MoveStanceGyroBranch" />
          </Fallback>
          <SetGyroState use_gyro="true" gyro_vel="40.0" random_speed="false" />
          <Fallback name="MoveStanceSelector">
            <Sequence name="TryEnhancedMove">
              <CheckShouldEnhanceStance target_stance="MOVE" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="Move_Enhanced" />
              <ChangeStance name="ChangeStanceEnhancedMove" stance="ENHANCED_MOVE" />
            </Sequence>
            <ChangeStance name="ChangeStanceMoveWithGyro" stance="MOVE" />
          </Fallback>
        </Sequence>
        <Sequence name="DefaultDefendBranch">
          <SetGyroState use_gyro="true" gyro_vel="80.0" random_speed="false" />
          <Fallback name="DefaultDefendStanceSelector">
            <Sequence name="TryEnhancedDefend">
              <CheckShouldEnhanceStance target_stance="DEFEND" accumulated_threshold="170" fallback_game_time="60" min_remaining_sec="1" branch="DefaultDefend_Enhanced" />
              <ChangeStance name="DefaultEnhancedDefendStance" stance="ENHANCED_DEFEND" />
            </Sequence>
            <ChangeStance name="DefaultDefendStance" stance="DEFEND" />
          </Fallback>
        </Sequence>
      </ReactiveFallback>
    </ReactiveSequence>
  </BehaviorTree>
</root>
```

### [resource_tree.xml](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/tree/resource_tree.xml)

```xml
<root main_tree_to_execute="ResourceTree">
  <BehaviorTree ID="ResourceTree">
    <ReactiveFallback name="ResourcePriorityRoot">
      <ReactiveSequence name="ReviveBranch">
        <CheckHealth threshold="0" mode="less" branch="ReviveBranch" />
        <ReactiveFallback>
          <Sequence name="FreeRevive">
            <CheckCanFreeResurrect />
            <RequestReviveAction revive_type="free" />
          </Sequence>
        </ReactiveFallback>
      </ReactiveSequence>
      <ReactiveSequence name="AttackFortTransformHealthExchangeBranch">
        <CheckAttackFortHealthExchangeNeeded branch="AttackFortTransformHealthExchangeBranch" />
        <CheckCoinRemaining threshold="100" mode="greater" branch="AttackFortTransformHealthExchangeBranch" />
        <RequestRemoteHealthExchangeAction />
      </ReactiveSequence>
      <ReactiveSequence name="NormalAmmoExchangeBranch">
        <ReactiveFallback name="NormalAmmoExchangeConditions">
          <CheckInZone zone_name="own_supply_zone" branch="NormalAmmoExchange" />
          <CheckInZone zone_name="own_outpost_zone" branch="NormalAmmoExchange" />
        </ReactiveFallback>
        <CheckAmmoLow ammo_threshold="150" branch="NormalAmmoExchange" />
        <CheckCoinRemaining threshold="100" mode="greater" branch="NormalAmmoExchange" />
        <CheckNormalExchangeCooldown cooldown_seconds="5.0" branch="NormalAmmoExchange" />
        <AccumulateAmmoPurchase step="50" />
      </ReactiveSequence>
    </ReactiveFallback>
  </BehaviorTree>
</root>
```

### [recovery_tree.xml](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/tree/recovery_tree.xml)

```xml
<root main_tree_to_execute="TunnelRecoverySubTree">
  <BehaviorTree ID="TunnelRecoverySubTree">
    <TunnelTimeoutBackoutAction timeout_s="15.0" max_backout_s="10.0" branch="TunnelBackout" />
  </BehaviorTree>
</root>
```

### [tactical_tree.xml](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/tree/tactical_tree.xml)

```xml
<root main_tree_to_execute="TacticalTree">
  <BehaviorTree ID="TacticalTree">
    <ReactiveFallback name="TacticalPrioritySelector">
      <Sequence name="AttackPriority">
        <ReactiveFallback name="AttackConditionSelector">
          <CheckAttackCondition name="CheckManualAttackCondition" branch="ManualAttackPriority" />
          <Sequence name="AutoAttackFortCondition">
            <CheckBigEnergyActive name="CheckAutoAttackFortBigEnergy" active_status="1" branch="AutoAttackFortCondition" />
            <CheckGameTimeWindow name="CheckAutoAttackFortWindow" min_remaining="0" max_remaining="120" branch="AutoAttackFortCondition" />
          </Sequence>
        </ReactiveFallback>
        <SetTacticalMode name="SetAttackMode" mode="attack" />
      </Sequence>
      <SetTacticalMode name="SetNormalMode" mode="normal" />
    </ReactiveFallback>
  </BehaviorTree>
</root>
```

### [gimbal_tree.xml](https://github.com/Walker152/navi_minco_bit/blob/8288b7520ecb635bb27f16b0d49e3cf304f37a72/src/decision/bt_manager/tree/gimbal_tree.xml)

```xml
<root main_tree_to_execute="GimbalTree">
  <BehaviorTree ID="GimbalTree">
    <ReactiveFallback name="GimbalPriorityRoot">
      <ReactiveSequence name="Priority1SpecialResponseScan">
        <CheckOutpostTarget name="CheckGimbalOutpostTarget" goal_distance_threshold="0.5" branch="Priority1SpecialResponseScan" />
        <SetGimbalPose name="SetOutpostInspectPose" mode="0" />
      </ReactiveSequence>
      <ReactiveSequence name="Priority3NormalScan">
        <SetGimbalPose name="SetNormalInspectPose" mode="1" />
        <ReactiveFallback name="GimbalScanStrategy">
          <ReactiveSequence name="AttackScan">
            <CheckTacticalModeCondition mode="attack" branch="AttackScan" />
            <SetGimbalPoseByAreaAction name="SetAttackGimbal" />
          </ReactiveSequence>
          <SetGimbalPoseByAreaAction name="SetNormalGimbal" />
        </ReactiveFallback>
      </ReactiveSequence>
    </ReactiveFallback>
  </BehaviorTree>
</root>
```
