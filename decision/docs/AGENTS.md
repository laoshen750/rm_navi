# AGENTS.md
## agent回答格式：
错误原因（如有）+ agent的改动 + 开发者（我）需要做什么

## 改代码规范：
建立src/backup文件夹,每次改动代码前备份原文件，保证下次可以直接回滚代码

## 了解项目：
你先去读src/trees/main_tree.xml和outpost_tree.xml这两个文件，了解该决策树的逻辑。
然后读src/src与src/include的.cpp/.hpp文件,这些节点文件是从不同项目下clone下来的，彼此之间可能存在一些冲突（命名空间、变量名）。

## 我的问题：
- include/rm_bt_decision下所有.hpp文件中include rm_bt_interfaces/msg的.hpp文件是否有误
- include/rm_bt_decision下所有.hpp文件中注册节点使用的factory是否未定义
- 这个项目目前的数据处理方式应该是节点文件直接从ros2中订阅数据 + 单个文件定义原子变量 + 节点间通过端口通信。如果不是告诉我全流程；如果是告诉我如何改成标准的ros_interface + blackboard + bt_manager形式
- 告诉我select_hp_at_least.cpp、self_hp_below.cpp、send_goal.cpp三个节点的作用（具体）

## 你的任务：
先了解项目再回答我上面的问题
> 注意项目的整体联系，数据处理方式