#!/usr/bin/env python3
"""独立的 ROS 2 比赛信息面板。从工作区根目录 source install/setup.bash 后运行。"""

import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from ros_interfaces.msg import GameInfo


TOPIC = "/sentry/game_info"
STAGES = ("未开始", "准备阶段", "15 秒自检", "5 秒倒计时", "比赛中", "比赛结算")
FIELDS = (
    ("game_time_remaining", "剩余时间（秒）", 420, 65535),
    ("coin_remaining", "己方金币", 0, 65535),
    ("enemy_outpost_hp", "对方前哨站血量", 1500, 65535),
    ("enemy_base_hp", "对方基地血量", 3000, 65535),
    ("small_energy_status", "小能量机关状态（0–3）", 0, 3),
    ("big_energy_status", "大能量机关状态（0–3）", 0, 3),
    ("fort_occupation_status", "堡垒占领状态（0–3）", 0, 3),
)


def make_message(stage, entries):
    values = {}
    for key, label, _, maximum in FIELDS:
        try:
            value = int(entries[key], 10)
        except ValueError:
            raise ValueError(f"{label}需要填写整数") from None
        if not 0 <= value <= maximum:
            raise ValueError(f"{label}的有效范围为 0–{maximum}")
        values[key] = value

    return GameInfo(
        game_status=stage,
        game_time_remaining=values["game_time_remaining"],
        coin_remaining=values["coin_remaining"],
        enemy_outpost_hp=values["enemy_outpost_hp"],
        enemy_base_hp=values["enemy_base_hp"],
        event_code=(values["small_energy_status"] << 3
                    | values["big_energy_status"] << 5
                    | values["fort_occupation_status"] << 25),
        # 0 是接收端的自动模式指令。255 走 switch 的 default 分支。
        manual_key=255,
    )


def run_panel(root, node):
    publisher = node.create_publisher(GameInfo, TOPIC, 1)
    root.title("伪裁判系统 · 比赛信息")
    panel = ttk.Frame(root, padding=12)
    panel.pack(fill="both", expand=True)
    panel.columnconfigure(1, weight=1)
    ttk.Label(panel, text="比赛阶段").grid(row=0, column=0, sticky="w")
    stage = ttk.Combobox(panel, state="readonly", values=STAGES, width=16)
    stage.current(0)
    stage.grid(row=0, column=1, sticky="ew")
    fields = {}
    for row, (key, label, default, _) in enumerate(FIELDS, start=1):
        ttk.Label(panel, text=label).grid(row=row, column=0, sticky="w", padx=(0, 12))
        entry = ttk.Entry(panel, width=12)
        entry.insert(0, str(default))
        entry.grid(row=row, column=1, sticky="ew", pady=2)
        fields[key] = entry

    status = tk.StringVar(value=f"发布话题 {TOPIC}")

    def publish():
        try:
            msg = make_message(stage.current(), {k: entry.get() for k, entry in fields.items()})
        except ValueError as error:
            status.set(str(error))
            return
        if not publisher.get_subscription_count():
            status.set("尚未发现订阅者，请启动决策节点或稍后重试")
            return
        msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
        status.set(f"已发布 · {stage.get()} · 剩余 {msg.game_time_remaining} 秒")

    ttk.Button(panel, text="发布一次", command=publish).grid(
        row=len(FIELDS) + 1, columnspan=2, sticky="ew", pady=(10, 4))
    ttk.Label(panel, textvariable=status).grid(row=len(FIELDS) + 2, columnspan=2, sticky="w")
    root.mainloop()


def main():
    root = tk.Tk()
    rclpy.init()
    try:
        node = Node("mock_referee_panel", enable_rosout=False, start_parameter_services=False)
        try:
            run_panel(root, node)
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
