# pragma once

#include "bt_manager/utils/nav_zone.hpp"
#include <behaviortree_cpp_v3/blackboard.h>
#include <behaviortree_cpp_v3/bt_factory.h>
#include <cstdint>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/twist.hpp>

namespace rm_bt_decision{
class Blackboard{
private:
    // 定义一个黑板变量
    std::shared_ptr<BT::Blackboard> blackboard_;

public:
    Blackboard(){
        blackboard_ = BT::Blackboard::create();

        /*
        下面就是blackboard_ -> set<T>(key, val)注册一些共享数据
        blackboard本质存储任意类型的map
        */
    }

    template <typename T> 
    void set(const std::string & key, const T & val){blackboard_-> set(key, val);}

    template <typename T> 
    auto get(const std::string & key) { return blackboard_-> get<T>(key); }

    std::shared_ptr<BT::Blackboard> getBlackboard() { return blackboard_; }
};

}