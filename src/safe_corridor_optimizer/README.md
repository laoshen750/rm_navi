# safe_corridor_optimazer安全走廊节点

## 算法库
基于

## 数学引擎
使用CasADi引擎进行符号计算和自动微分求解，在本项目中用于求解安全走廊区域里的最佳路径
不是通用AD工具不能对已有代码求导，必须用CasADi语法建模；不是CAS，符号操作能力有限

## 后续
- optimizer、CasADi、IPOPT算法核心尚未完全剥离
- 适配实际机器人模型
- rviz调试安全走廊可视化
- 接入global_costmap
- 接入正式BT（加上lifestyle），目前只能脱离BT来测试

## 目前不太懂的
- action文件发挥作用机制
- BT工作机制
- CMakeLists组织方式
- 去看北理工的决策算法，研究BehaviorTree.CPP
[追梦战队](! https://github.com/Walker152/navi_minco_bit)，基于开源写一个行为树