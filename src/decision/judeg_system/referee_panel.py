#!/usr/bin/env python3
"""独立的 ROS 2 伪裁判面板。从工作区根目录 source install/setup.bash 后运行。"""

import math
import tkinter as tk
from tkinter import ttk

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from ros_interfaces.msg import GameInfo, RadarInfo, SentryInfoOffline, SentryInfoOnline, TeamInformation


TOPIC = "/sentry/game_info"
STAGES = ("未开始", "准备阶段", "15 秒自检", "5 秒倒计时", "比赛中", "比赛结算")
GAME_FIELDS = (
    ("game_time_remaining", "剩余时间（秒）", 420, 65535),
    ("coin_remaining", "己方金币", 0, 65535),
    ("enemy_outpost_hp", "对方前哨站血量", 1500, 65535),
    ("enemy_base_hp", "对方基地血量", 3000, 65535),
    ("small_energy_status", "小能量机关状态（0–3）", 0, 3),
    ("big_energy_status", "大能量机关状态（0–3）", 0, 3),
    ("fort_occupation_status", "堡垒占领状态（0–3）", 0, 3),
)

# 第四列是整数上限；浮点字段使用闭区间。默认值仅用于面板上的首帧。
F32_MAX = float.fromhex("0x1.fffffep127")
ONLINE_FIELDS = (
    ("current_heat", "当前热量 current_heat", 0, 65535),
    ("heat_limit", "热量上限 heat_limit", 0, 65535),
    ("cooling_value", "每秒冷却值 cooling_value", 0, 65535),
    ("self_health", "原始血量（黑板取整除以 4）", 400, 65535),
    ("bullets_remaining", "剩余发弹量", 300, 65535),
    ("energy_ratio", "底盘能量档位（0–7）", 6, 7),
    ("speed_monitor_angle", "测速模块朝向（度）", 0, (-F32_MAX, F32_MAX)),
    ("is_disengaged", "脱战状态（0/1）", 1, 1),
    ("can_activate_energy", "允许激活能量机关（0/1）", 0, 1),
    ("can_free_resurrect", "允许免费复活（0/1）", 0, 1),
    ("can_instant_resurrect", "允许立即复活（0/1）", 0, 1),
    ("instant_resurrect_cost", "立即复活花费", 0, 1023),
    ("ammo_exchanged_local", "本地累计兑换量", 0, 2047),
    ("remote_ammo_exchange_count", "远程兑换弹量次数", 0, 15),
    ("remote_health_exchange_count", "远程兑换血量次数", 0, 15),
    ("remaining_ammo_exchange", "剩余可兑换量", 0, 2047),
    ("current_stance", "当前姿态（1–3 普通，4–6 强化）", 3, 6),
) + tuple(
    (f"{variant}_{stance}_remaining_time", f"{variant_label}{stance_label}剩余秒数", 0, 255)
    for variant, variant_label in (("normal", "普通"), ("enhanced", "强化"))
    for stance, stance_label in (("attack", "攻击"), ("defend", "防御"), ("move", "移动"))
)
OFFLINE_FIELDS = (
    ("lifter_current_pos", "升降位置（0 上 / 1 下 / 2 中）", 0, 2),
    ("is_transformable", "可变形（0/1）", 1, 1),
    ("transform_state", "变形进度（0–1）", 0, (0.0, 1.0)),
    ("capacitor_capacity", "电容容量（%）", 100, 100),
    ("tunnel_yaw_aligned", "底盘航向已对齐（0/1）", 0, 1),
    ("yaw_camerainit_to_gimbal", "云台初始偏航（协议值）", 0, (-F32_MAX, F32_MAX)),
)
TEAM_FIELDS = (
    ("base_hp", "己方基地血量", 3000, 65535),
    ("outpost_hp", "己方前哨站血量", 1500, 65535),
) + tuple(
    (f"ally_{i}_{key}", f"队友 {i} · {label}", default, limit)
    for i in range(1, 5)
    for key, label, default, limit in (
        ("id", "ID", i, 255), ("hp", "血量", 0, 65535),
        ("x", "小地图 X（米）", 0, (-math.inf, math.inf)),
        ("y", "小地图 Y（米）", 0, (-math.inf, math.inf)),
    )
)
RADAR_FIELDS = (
    ("enemy_coin_left", "对方剩余金币", 0, 65535),
    ("enemy_coin_accumulated", "对方累计金币", 0, 65535),
)
VELOCITY_FIELDS = tuple(
    (f"{kind}_{axis}", f"{kind}.{axis}（{unit}）", 0, (-math.inf, math.inf))
    for kind, unit in (("linear", "m/s"), ("angular", "rad/s"))
    for axis in "xyz"
)
PAGES = (
    ("比赛", TOPIC, GameInfo, GAME_FIELDS, ""),
    ("在线", "/sentry/online_info", SentryInfoOnline, ONLINE_FIELDS, ""),
    ("离线", "/sentry/offline_info", SentryInfoOffline, OFFLINE_FIELDS,
     "发送无目标状态（target_valid = false）。"),
    ("队伍", "/sentry/team_info", TeamInformation, TEAM_FIELDS, ""),
    ("雷达", "/sentry/radar_info", RadarInfo, RADAR_FIELDS,
     "发送金币及空的有效目标列表。"),
    ("速度", "/cmd_vel", Twist, VELOCITY_FIELDS, "同一话题上的所有匹配订阅者均可收到速度。"),
)


def read_value(raw, label, limit):
    if isinstance(limit, tuple):
        try:
            value = float(raw)
        except ValueError:
            raise ValueError(f"{label}需要填写数值") from None
        if not math.isfinite(value) or not limit[0] <= value <= limit[1]:
            raise ValueError(f"{label}超出有效数值范围")
        return value
    try:
        value = int(raw, 10)
    except ValueError:
        raise ValueError(f"{label}需要填写整数") from None
    if not 0 <= value <= limit:
        raise ValueError(f"{label}的有效范围为 0–{limit}")
    return value


def make_message(msg_type, values, stage):
    if msg_type is Twist:
        msg = Twist()
        for axis in "xyz":
            setattr(msg.linear, axis, values[f"linear_{axis}"])
            setattr(msg.angular, axis, values[f"angular_{axis}"])
        return msg
    if msg_type is TeamInformation:
        msg = TeamInformation(base_hp=values["base_hp"], outpost_hp=values["outpost_hp"])
        for i, ally in enumerate(msg.allies, start=1):
            ally.robot_id = values[f"ally_{i}_id"]
            ally.robot_hp = values[f"ally_{i}_hp"]
            ally.position.position.x = values[f"ally_{i}_x"]
            ally.position.position.y = values[f"ally_{i}_y"]
            ally.position.orientation.w = 1.0
        return msg
    if msg_type is RadarInfo:
        return RadarInfo(**values)
    if msg_type is SentryInfoOffline:
        return SentryInfoOffline(
            lifter_current_pos=values["lifter_current_pos"],
            is_transformable=bool(values["is_transformable"]),
            transform_state=values["transform_state"],
            capacitor_capacity=values["capacitor_capacity"],
            tunnel_yaw_aligned=bool(values["tunnel_yaw_aligned"]),
            yaw_camerainit_to_gimbal=values["yaw_camerainit_to_gimbal"],
        )
    if msg_type is SentryInfoOnline:
        stance = values["current_stance"]
        if stance == 0:
            raise ValueError("当前姿态的有效范围为 1–6")
        timers = 0
        for variant, start in (("normal", 0), ("enhanced", 32)):
            for i, kind in enumerate(("attack", "defend", "move")):
                timers |= values[f"{variant}_{kind}_remaining_time"] << (start + 8 * i)
        return SentryInfoOnline(
            current_heat=values["current_heat"], heat_limit=values["heat_limit"],
            cooling_value=values["cooling_value"], self_health=values["self_health"],
            bullets_remaining=values["bullets_remaining"], energy_ratio=values["energy_ratio"],
            speed_monitor_angle=values["speed_monitor_angle"],
            sentry_info_1=(values["ammo_exchanged_local"]
                           | values["remote_ammo_exchange_count"] << 11
                           | values["remote_health_exchange_count"] << 15
                           | values["can_free_resurrect"] << 19
                           | values["can_instant_resurrect"] << 20
                           | values["instant_resurrect_cost"] << 21),
            sentry_info_2=(values["is_disengaged"] | values["remaining_ammo_exchange"] << 1
                           | ((stance - 1) % 3 + 1) << 12 | values["can_activate_energy"] << 14
                           | int(stance > 3) << 15),
            sentry_info_3=timers,
        )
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
    root.title("伪裁判系统")
    panel = ttk.Frame(root, padding=12)
    panel.pack(fill="both", expand=True)
    tabs = ttk.Notebook(panel)
    tabs.pack(fill="both", expand=True)
    for title, topic, msg_type, fields, note in PAGES:
        tab = ttk.Frame(tabs, padding=8)
        tabs.add(tab, text=title)
        add_form(tab, node, topic, msg_type, fields, note)
    root.mainloop()


def add_form(tab, node, topic, msg_type, fields, note):
    publisher = node.create_publisher(msg_type, topic, 1)
    tab.columnconfigure(1, weight=1)
    ttk.Label(tab, text=topic).grid(row=0, columnspan=2, sticky="w")
    stage = None
    if msg_type is GameInfo:
        ttk.Label(tab, text="比赛阶段").grid(row=1, column=0, sticky="w")
        stage = ttk.Combobox(tab, state="readonly", values=STAGES, width=16)
        stage.current(0)
        stage.grid(row=1, column=1, sticky="ew")
    entries = {}
    rows = (len(fields) + 1) // 2 if len(fields) > 12 else len(fields)
    for index, (key, label, default, _) in enumerate(fields):
        row = 2 + index % rows
        column = 2 * (index // rows)
        ttk.Label(tab, text=label).grid(row=row, column=column, sticky="w", padx=(8, 4))
        entry = ttk.Entry(tab, width=12)
        entry.insert(0, str(default))
        entry.grid(row=row, column=column + 1, sticky="ew", pady=2)
        entries[key] = entry
    end = rows + 2
    if note:
        ttk.Label(tab, text=note).grid(row=end, columnspan=2, sticky="w")
    status = tk.StringVar(tab)

    def publish():
        try:
            values = {key: read_value(entries[key].get(), label, limit)
                      for key, label, _, limit in fields}
            msg = make_message(msg_type, values, stage.current() if stage is not None else 0)
        except ValueError as error:
            status.set(str(error))
            return
        if not publisher.get_subscription_count():
            status.set("尚未发现订阅者，请启动订阅节点或稍后重试")
            return
        if msg_type is not Twist:
            msg.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(msg)
        status.set(f"已发布一帧至 {topic}")

    ttk.Button(tab, text="发布一次", command=publish).grid(
        row=end + 1, columnspan=2, sticky="ew", pady=(10, 4))
    ttk.Label(tab, textvariable=status).grid(row=end + 2, columnspan=2, sticky="w")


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
