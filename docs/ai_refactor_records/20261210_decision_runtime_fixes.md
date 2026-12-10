# decision 运行链路修复记录

## User Intent

修复 `/decision` 中会导致编译、行为树加载和运行时黑板读取失败的问题。

## Scope

仅修改 `rm_bt_decision` 的包元数据、节点注册、黑板默认值、ROS 接口声明、SendGoal、XML 语法和静态兼容项。

## Out of Scope

未修改比赛坐标、导航策略优先级、裁判协议位段或 Nav2 配置；未执行构建。

## Modifier Changes

补全 CMake/package/launch；修正 XML；补充 `SetNavMode` 和 `SendGoal` 注册；修正 SendGoal 的构造、目标模式和黑板类型；修正 CheckTunnelDeformation 声明；补充关键黑板默认值；统一 ros_interfaces 消息头文件；移除资源树中未实现的 `AccumulateAmmoPurchase` 节点；移除未定义区域可视化和参数管理依赖。

## Auditor Review

### Checks performed

- [x] XML 静态解析
- [x] package.xml XML 解析
- [x] git diff --check
- [x] 备份修改前文件到 `decision/src/rm_bt_decision/src/backup`
- [ ] 构建验证

### Issues found

真实 ROS 接口包 `ros_interfaces` 位于仓库其他模块，依赖是否已被工作空间安装仍需构建环境确认。部分历史节点声明/实现重复，尚未进行大范围删除。

### Final result

NEEDS_FIX
