#!/usr/bin/env python3
"""
仿真速度桥节点：
订阅/cmd_vel_mpc、查询camera_init -> base_link的TF、进行坐标旋转。
额外添加超时停车的仿真适配项。
"""

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import Clock
from rclpy.clock import ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from tf2_ros import Buffer, TransformListener, TransformException
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist

import math
import time
import threading

class SVB_Node(Node):
    def __init__(self):
        super().__init__('sim_velcity_bridge_node')

        self.declare_parameter('world_frame', 'camera_init')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('input_topic', '/cmd_vel_mpc')
        self.declare_parameter('output_topic', '/cmd_vel_chassis')
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('command_timeout', 0.2)

        self.world_frame_ = self.get_parameter('world_frame').value
        self.base_frame_ = self.get_parameter('base_frame').value
        self.publish_rate_ = self.get_parameter('publish_rate').value
        self.command_timeout_ = self.get_parameter('command_timeout').value
        if self.publish_rate_ <= 0 or self.command_timeout_ <= 0:
            raise ValueError('publish_rate and command_timeout must be positive')

        # 缓存上一帧的消息
        self.latest_cmd_ = None
        self.last_recv_time_ = None

        # 上锁，保证共享消息同时更新同时被读取
        self.cmd_lock = threading.Lock()

        # 时用两个互斥的回调组用于创建订阅器、定时器
        self.sub_group = MutuallyExclusiveCallbackGroup()
        self.timer_group = MutuallyExclusiveCallbackGroup()

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE  # 可靠传输
        )

        self.sub = self.create_subscription(
            Twist,
            self.get_parameter('input_topic').value,
            self.cmd_callback,
            qos,
            callback_group = self.sub_group
        )

        self.pub = self.create_publisher(
            Twist,
            self.get_parameter('output_topic').value,
            qos,
        )

        self.tf_buffer = Buffer(node = self)
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)

        # 使用稳定时钟（只增不减）
        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        # 创建周期性定时器
        self.timer = self.create_timer(
            1.0 / self.publish_rate_,
            self.timer_callback,
            callback_group=self.timer_group,
            clock=self.steady_clock
        )

        self.get_logger().info(
            "Velocity transformer started: "
            "camera_init -> base_link, 50 Hz"
        )

    def timer_callback(self):
        """定时器回调函数：
        检查是否收到有效命令（是否过期）
        查选最新的camera_init -> base_link(要检查是否足够新)
        转换速度
        发布/cmd_vel_chassis
        上述步骤有失败立即发布0速度
        """
        output = Twist()

        # 使用上下文管理器
        with self.cmd_lock:
            cmd = self.latest_cmd_
            recv_time = self.last_recv_time_

        if(cmd is None or recv_time is None):
            self.pub.publish(output)
            return

        # 命令过期发布停车命令（使用稳定时钟）
        now = time.monotonic()
        if(now - recv_time > self.command_timeout_):
            self.pub.publish(output)
            return

        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame_,    # target_frame
                self.world_frame_,   # source_frame
                Time()
            )
            rotation = transform.transform.rotation

            q = rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z *q.z),)

            output.linear.x = (math.cos(yaw) * cmd.linear.x - 
                               math.sin(yaw) * cmd.linear.y)
            output.linear.y = (math.sin(yaw) * cmd.linear.x + 
                            math.cos(yaw) * cmd.linear.y)
            output.angular.z = cmd.angular.z
            output.linear.z = 0.0
            output.angular.x = 0.0
            output.angular.y = 0.0

            values = (
                output.linear.x,
                output.linear.y,
                output.angular.z
            )
            if not all(
                math.isfinite(v)
                for v in values
            ):
                raise ValueError("Non-finite transformed velocity")
            
        except (TransformException, ValueError) as e:
            output = Twist()
            self.get_logger().warn(
                f"Velocity transform {self.world_frame_} -> {self.base_frame_} failed: {e}",
                throttle_duration_sec=2.0)

        self.pub.publish(output)
       

    def cmd_callback(self, msg):
        """订阅者回调：
        接收Twist,检查数据合法性,缓存命令,记录ROS接收时间与单调墙接收时间"""
        if not (math.isfinite(msg.linear.x) and math.isfinite(msg.linear.y) and math.isfinite(msg.angular.z)):
            with self.cmd_lock:
                self.latest_cmd_ = None
                self.last_recv_time_ = None
            self.get_logger().warning("Received invalid MPC velocity", throttle_duration_sec=2.0)
            return

        # 得到一个稳定时间
        recv_time = time.monotonic()

        values = (
            msg.linear.x,
            msg.linear.y,
            msg.angular.z,
        )

        with self.cmd_lock:
            self.latest_cmd_ = msg
            self.last_recv_time_ = recv_time

def main(args=None):
    rclpy.init(args=args)

    node = SVB_Node()

    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()