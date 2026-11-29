
"""采集导航、定位与资源指标，结束后仅输出中文PNG图表。
用法：python3 test_nav_perf.py --ros --duration 120 --outdir perf_plots
默认采集整机及自动发现的导航进程；--process 可指定进程关键字。
中间数据在内存中传递，不导出CSV、JSON或文本报告。
"""

import argparse
import csv
import os
import sys
import threading
import time

import psutil

try:
    import rclpy
    HAS_ROS = True
except ImportError:
    rclpy = None
    HAS_ROS = False

# 1. 话题配置
#    mode:
#      event    记录事件时间戳，相邻间隔为发布周期，不代表计算耗时
#      control  控制指令，用于统计控制频率
#      planning 规划尝试，判定成功/失败
#      replan   重规划触发
#      duration 消息直接携带耗时 (std_msgs/Float64, 单位 ms)
TOPICS = {
    "frontend_path_interval": {
        "topic": "/astar_path_vis",
        "type": "nav_msgs/msg/Path",
        "mode": "event",
    },
    "rogmap_update": {
        "topic": "",
        "type": "std_msgs/msg/Header",
        "mode": "event",
    },
    "control": {
        "topic": "/cmd_vel_mpc",
        "type": "geometry_msgs/msg/Twist",
        "mode": "control",
    },
    "optimized_path_interval": {
        "topic": "/opt_path_vis",
        "type": "nav_msgs/msg/Path",
        "mode": "event",
    },
    "replan": {
        "topic": "",
        "type": "std_msgs/msg/Empty",
        "mode": "replan",
    },
    "minco_optimization": {
        "topic": "",  # 留空则不订阅；若算法发布耗时话题，填上并按 duration 模式
        "type": "std_msgs/msg/Float64",
        "mode": "duration",
    },
}

# 3. 记录器
class Recorder:
    def __init__(self):
        self.host_resources = []
        self.process_resources = []
        self.timing = []       # (metric, ts, dur_ms|None)
        self.control = []      # ts
        self.planning = []     # (ts, success)
        self.replan = []       # ts
        self.localization = []
        self.lio_odometry = []
        self._lock = threading.Lock()

    # 这里注意传入的dur必须是毫秒值
    def add_timing(self, metric, ts, dur_ms=None):
        with self._lock:
            self.timing.append((metric, ts, dur_ms))

    def add_control(self, ts):
        with self._lock:
            self.control.append(ts)

    def add_planning(self, ts, success):
        with self._lock:
            self.planning.append((ts, bool(success)))

    def add_replan(self, ts):
        with self._lock:
            self.replan.append(ts)

    # 内存数据直接交给绘图模块。
    def plot_data(self):
        return {
            "cpu_mem": [], "host_resources": self.host_resources,
            "process_resources": self.process_resources,
            "timing": [dict(metric=m, timestamp=t, duration_ms=d) for m,t,d in self.timing],
            "control": [dict(timestamp=t) for t in self.control],
            "planning": [dict(timestamp=t, success=int(v)) for t,v in self.planning],
            "replan": [dict(timestamp=t) for t in self.replan],
            "localization": self.localization, "lio_odometry": self.lio_odometry,
            "gicp": [], "lio_performance": [], "summary": {},
        }


class ResourceMonitor:
    """整机与导航进程分开统计；每秒重新发现，支持晚启动和重启。"""
    NAMES = {"component_container", "component_container_mt", "pointlio_mapping",
             "gicp_node", "planner_server", "controller_server", "bt_navigator",
             "behavior_server", "smoother_server", "velocity_smoother", "map_server",
             "cloud_registered_crop_filter", "sim_velocity_bridge.py"}

    def __init__(self, keyword):
        self.keyword = keyword
        self.processes = {}
        self.next_discovery = 0
        psutil.cpu_percent(None)

    def sample(self, rec):
        now = time.time()
        if time.monotonic() >= self.next_discovery:
            self.next_discovery = time.monotonic()+1
            found = {}
            for proc in psutil.process_iter(["name", "cmdline"]):
                try:
                    if proc.pid == os.getpid():
                        continue
                    cmd = proc.info["cmdline"] or []
                    name = proc.info["name"] or ""
                    # Only executable/script arguments, never the shell's whole command string.
                    tokens = [os.path.basename(v) for v in cmd[:2]]
                    matched = (any(self.keyword in v for v in [name]+tokens) if self.keyword
                               else any(v in self.NAMES for v in [name]+tokens))
                    if not matched:
                        continue
                    key = (proc.pid, proc.create_time())
                    if key not in self.processes:
                        proc.cpu_percent(None)
                    found[key] = self.processes.get(key, proc)
                except (psutil.NoSuchProcess, psutil.AccessDenied):
                    continue
            self.processes = found
        mem = psutil.virtual_memory()
        rec.host_resources.append(dict(timestamp=now, cpu_percent=psutil.cpu_percent(None),
            rss_mb=(mem.total-mem.available)/1024**2))
        cpu = rss = 0.0
        count = 0
        for proc in self.processes.values():
            try:
                cpu += proc.cpu_percent(None)
                rss += proc.memory_info().rss/1024**2
                count += 1
            except (psutil.NoSuchProcess, psutil.AccessDenied):
                pass
        rec.process_resources.append(dict(timestamp=now, cpu_percent=cpu if count else float("nan"),
            rss_mb=rss if count else float("nan"), process_count=count))

# 4. 进程查找
# # MINCO 日志解析
# #    日志格式示例: 1699999999.123 [MINCO] enter
# def _extract_ts(line):
#     tok = line.strip().split()[0] if line.strip() else ""
#     try:
#         return float(tok)
#     except ValueError:
#         return None


# def parse_minco_log(path, enter_tag, exit_tag):
#     enter, exit_ = [], []
#     with open(path, "r", errors="ignore") as f:
#         for line in f:
#             if enter_tag in line:
#                 t = _extract_ts(line)
#                 if t is not None:
#                     enter.append(t)
#             elif exit_tag in line:
#                 t = _extract_ts(line)
#                 if t is not None:
#                     exit_.append(t)
#     n = min(len(enter), len(exit_))
#     return [(exit_[i], (exit_[i] - enter[i]) * 1000.0)
#             for i in range(n) if exit_[i] >= enter[i]]

# 5. ROS2 订阅桥
# 从消息中取时间戳
def _stamp_or_now(msg, now):
    h = getattr(msg, "header", None)
    if h is not None and hasattr(h, "stamp"):
        s = h.stamp
        t = float(s.sec) + float(s.nanosec) * 1e-9
        if t > 0:
            return t
    return now

# 从消息中提取是否规划成功的字段
def _is_planning_success(msg):
    poses = getattr(msg, "poses", None)
    if poses is not None:
        return len(poses) > 0
    status = getattr(msg, "status", None)
    if status is not None:
        try:
            return int(status) == 0
        except (TypeError, ValueError):
            return False
    return True


class RosBridge:
    def __init__(self, recorder, topic_cfg, args):
        self.rec = recorder
        self.cfg = topic_cfg
        self.node = rclpy.create_node("nav_perf_tester", parameter_overrides=[
            rclpy.parameter.Parameter("use_sim_time", value=not args.wall_time)])
        from tf2_ros import Buffer, TransformListener
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.args = args
        self.pending_truth = []
        self.node.create_subscription(Odometry, args.truth_topic, self._truth, qos_profile_sensor_data)
        self.node.create_subscription(Odometry, args.lio_topic, self._lio, qos_profile_sensor_data)
        self.node.create_timer(0.05, self._match_truth)


        from rosidl_runtime_py.utilities import get_message
        for key, c in topic_cfg.items():
            if not c.get("topic"):
                continue
            msg_cls = get_message(c["type"])
            self.node.create_subscription(
                msg_cls,
                c["topic"],
                lambda msg, k=key: self._on_msg(k, msg),
                qos_profile_sensor_data,
            )
            self.node.get_logger().info(f"订阅 {c['topic']} -> {key}")

    def _on_msg(self, key, msg):
        mode = self.cfg[key]["mode"]
        now = self.node.get_clock().now().nanoseconds * 1e-9
        if mode == "duration":
            self.rec.add_timing(key, now, float(getattr(msg, "data", 0.0)))
            return
        ts = _stamp_or_now(msg, now)
        if mode == "event":
            self.rec.add_timing(key, ts)
        elif mode == "control":
            self.rec.add_control(ts)
        elif mode == "planning":
            self.rec.add_planning(ts, _is_planning_success(msg))
        elif mode == "replan":
            self.rec.add_replan(ts)

    @staticmethod
    def _pose_fields(pose, prefix=""):
        p, q = pose.position, pose.orientation
        return dict(zip([prefix + k for k in ("x", "y", "z", "qx", "qy", "qz", "qw")],
                        (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))

    def _lio(self, msg):
        self.rec.lio_odometry.append(dict(stamp=_stamp_or_now(msg, 0),
            frame=msg.header.frame_id, child=msg.child_frame_id, **self._pose_fields(msg.pose.pose)))

    # 真值时间戳
    def _truth(self, msg):
        self.pending_truth.append((time.monotonic(), msg))
        self._match_truth()

    """
    注意self.pending_truth的传参(msg中涉及TF)
    该函数负责把真值位姿与TF按时间戳匹配
    force全程只用了默认值
    """
    def _match_truth(self, force=False):
        from rclpy.time import Time
        waiting = []
        for arrival, msg in self.pending_truth:
            row = dict(stamp=_stamp_or_now(msg, 0), status="ok", error="",
                       truth_frame=msg.header.frame_id, truth_child=msg.child_frame_id,
                       **self._pose_fields(msg.pose.pose, "truth_"))
            try:
                if msg.child_frame_id != self.args.base_frame or row["stamp"] <= 0:
                    raise ValueError("truth child frame mismatch or zero timestamp")
                stamp = Time.from_msg(msg.header.stamp)
                # Exact-time TF lookup: never substitute the latest transform.
                # 分别查询lio和global的同一时刻TF
                for prefix, parent in [("lio_", self.args.local_frame), ("global_", self.args.map_frame)]:
                    try:
                        tf = self.buffer.lookup_transform(parent, self.args.base_frame, stamp)
                        t, q = tf.transform.translation, tf.transform.rotation
                        row.update(dict(zip([prefix + k for k in ("x", "y", "z", "qx", "qy", "qz", "qw")],
                                            (t.x,t.y,t.z,q.x,q.y,q.z,q.w))))
                    except Exception as exc:
                        row["status"] = prefix + "tf_missing"
                        row["error"] = str(exc)
                        if prefix == "lio_":
                            break
                if row["status"] != "ok" and not force and time.monotonic()-arrival < self.args.tf_wait:
                    waiting.append((arrival,msg))
                    continue
            except Exception as exc:
                row["status"], row["error"] = "invalid_truth", str(exc)
            self.rec.localization.append(row)
        self.pending_truth = waiting

class MetricTail:
    def __init__(self, path, output, include_existing=False):
        self.path, self.output = path, output
        self.identity = None
        self.offset = 0
        self.header = None
        self.rows = []
        if os.path.isfile(path):
            st = os.stat(path)
            self.identity = (st.st_dev, st.st_ino)
            with open(path, "rb") as f:
                self.header = f.readline().decode().strip()
            self.offset = 0 if include_existing else st.st_size

    def poll(self):
        try:
            st = os.stat(self.path)
            identity = (st.st_dev, st.st_ino)
            if identity != self.identity or st.st_size < self.offset:
                self.offset = 0
                self.identity = identity
            with open(self.path, "rb") as f:
                f.seek(self.offset)
                if self.offset == 0:
                    line = f.readline()
                    if not line.endswith(b"\n"):
                        return
                    header = line.decode().strip()
                    if self.header and header != self.header:
                        raise ValueError("CSV schema changed: " + self.path)
                    self.header = header
                    self.offset = f.tell()
                while True:
                    line = f.readline()
                    if not line.endswith(b"\n"):
                        break
                    self.offset = f.tell()
                    values = next(csv.reader([line.decode().strip()]))
                    if len(values) == len(next(csv.reader([self.header]))):
                        self.rows.append(values)
        except FileNotFoundError:
            pass

    def records(self):
        self.poll()
        if not self.header:
            return []
        keys = next(csv.reader([self.header]))
        return [dict(zip(keys, values)) for values in self.rows]


#  主流程
def parse_args():
    ap = argparse.ArgumentParser(description="导航算法性能自动化测试 - 采集端")
    ap.add_argument("--process", default="", help="导航可执行文件或脚本名关键字（默认自动发现）")
    ap.add_argument("--duration", type=float, default=60.0, help="采集时长 (s)")
    ap.add_argument("--sample-interval", type=float, default=0.1, help="CPU/内存采样周期 (s)")
    ap.add_argument("--outdir", default="./perf_plots", help="输出目录")
    ap.add_argument("--ros", action="store_true", help="启用 ROS2 话题订阅")
    ap.add_argument("--truth-topic", default="/odom", help="Gazebo真值Odometry，必须确认为物理真值")
    ap.add_argument("--lio-topic", default="/aft_mapped_to_init")
    ap.add_argument("--base-frame", default="base_link")
    ap.add_argument("--local-frame", default="camera_init")
    ap.add_argument("--map-frame", default="map")
    ap.add_argument("--tf-wait", type=float, default=0.5, help="等待同时间TF的墙钟秒数")
    ap.add_argument("--wall-time", action="store_true", help="不用仿真时钟")
    ap.add_argument("--gicp-csv", default="src/perception/icp_relocalization/gicp_relocalization_results.csv")
    ap.add_argument("--lio-performance-csv", default="/tmp/point_lio_log/performance.csv")
    ap.add_argument("--include-existing-metrics", action="store_true", help="离线导入已有CSV；默认只收集本次新增行")
    ap.add_argument("--world-to-map", type=float, nargs=6, help="T_map_world的xyz/rpy，角度rad；不填不算绝对误差")
    args = ap.parse_args()
    if args.duration < 0 or args.sample_interval <= 0 or args.tf_wait < 0:
        ap.error("duration/tf-wait必须非负，sample-interval必须正数")
    return args


def main():
    args = parse_args()
    rec = Recorder()
    tails = [MetricTail(args.gicp_csv, "gicp_results.csv", args.include_existing_metrics),
             MetricTail(args.lio_performance_csv, "lio_performance.csv", args.include_existing_metrics)]

    monitor = ResourceMonitor(args.process)

    # ---- ROS2 ----
    node = None
    if args.ros:
        if not HAS_ROS:
            sys.exit("[ERROR] 未检测到 rclpy，无法使用 --ros，请先 source ROS2 环境")
        rclpy.init()
        node = RosBridge(rec, TOPICS, args)
        print("[INFO] ROS2 订阅已启动")

    # ---- 主循环 ----
    start = time.monotonic()
    next_sample = time.time()
    try:
        while time.monotonic() - start < args.duration:
            now = time.time()
            if now >= next_sample:
                monitor.sample(rec)
                next_sample = now + args.sample_interval
            if node is not None:
                # Drain high-rate TF/clock callbacks; one callback per 10 ms
                # caps the whole executor at 100 Hz and starves TF reception.
                deadline = time.monotonic() + 0.01
                while time.monotonic() < deadline:
                    rclpy.spin_once(node.node, timeout_sec=0.001)
            for tail in tails:
                tail.poll()
            if node is None:
                time.sleep(0.01)
    except KeyboardInterrupt:
        print("\n[INFO] 手动中断，绘制已采集数据")

    if node is not None:
        node._match_truth(force=True)
        node.node.destroy_node()
        rclpy.shutdown()

    data = rec.plot_data()
    data["gicp"], data["lio_performance"] = [tail.records() for tail in tails]
    sys.dont_write_bytecode = True
    from analyze_nav_perf import render_plots
    render_plots(data, args.outdir, args.world_to_map)
    print(f"[INFO] 中文图表已输出到 {args.outdir}")

if __name__ == "__main__":
    main()
