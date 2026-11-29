#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""导航性能中文图表；只输出PNG。支持读取历史CSV或由采集端直接传入内存数据。"""

import argparse
import bisect
import csv
import json
import os
from collections import defaultdict

import numpy as np
import tempfile
import atexit
_cache = tempfile.TemporaryDirectory(prefix="nav_perf_plot_cache_")
atexit.register(_cache.cleanup)
os.environ["MPLCONFIGDIR"] = _cache.name
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams.update({
    "font.family": ["Noto Sans CJK JP", "Droid Sans Fallback", "DejaVu Sans"],
    "axes.unicode_minus": False,
    "figure.dpi": 120,
    "axes.grid": True,
    "grid.alpha": 0.3,
    "axes.spines.top": False,
    "axes.spines.right": False,
})

# 读取
def read_csv(path):
    if not os.path.isfile(path):
        return []
    with open(path, newline="") as f:
        return [r for r in csv.DictReader(f)]


def load_all(indir):
    d = {
        "localization": read_csv(os.path.join(indir, "localization.csv")),
        "gicp": read_csv(os.path.join(indir, "gicp_results.csv")),
        "lio_performance": read_csv(os.path.join(indir, "lio_performance.csv")),
        "lio_odometry": read_csv(os.path.join(indir, "lio_odometry.csv")),
        "cpu_mem": read_csv(os.path.join(indir, "cpu_mem_log.csv")),
        "timing": read_csv(os.path.join(indir, "timing_events.csv")),
        "control": read_csv(os.path.join(indir, "control_events.csv")),
        "planning": read_csv(os.path.join(indir, "planning_events.csv")),
        "replan": read_csv(os.path.join(indir, "replan_events.csv")),
    }
    summ_path = os.path.join(indir, "summary.json")
    d["summary"] = {}
    if os.path.isfile(summ_path):
        with open(summ_path, encoding="utf-8") as f:
            d["summary"] = json.load(f)
    return d


def collect_timestamps(d):
    ts = []
    ts += [float(r["timestamp"]) for r in d["timing"]]
    ts += [float(r["timestamp"]) for r in d["control"]]
    ts += [float(r["timestamp"]) for r in d["planning"]]
    ts += [float(r["timestamp"]) for r in d["replan"]]
    return min(ts) if ts else 0.0

# 通用计算
def timing_durations(rows):
    """{metric: (ts_array, dur_array_ms)}；无 duration 字段时用事件间隔推算"""
    by = defaultdict(list)
    for r in rows:
        by[r["metric"]].append(r)
    out = {}
    for m, rs in by.items():
        rs.sort(key=lambda r: float(r["timestamp"]))
        ts, durs = [], []
        for i, r in enumerate(rs):
            if r.get("duration_ms") not in (None, ""):
                ts.append(float(r["timestamp"]))
                durs.append(float(r["duration_ms"]))
            elif i > 0:
                gap = (float(rs[i]["timestamp"]) - float(rs[i - 1]["timestamp"])) * 1000.0
                if gap > 0:
                    ts.append(float(rs[i]["timestamp"]))
                    durs.append(gap)
        out[m] = (np.array(ts), np.array(durs))
    return out


def binned_rate(ts, bin_size=1.0):
    """按 bin_size 秒分桶统计频率，返回 (相对时间, Hz)"""
    ts = sorted(ts)
    if len(ts) < 2:
        return np.array([]), np.array([])
    t0, t1 = ts[0], ts[-1]
    nbin = max(1, int(np.ceil((t1 - t0) / bin_size)))
    idx = np.clip(((np.array(ts) - t0) / bin_size).astype(int), 0, nbin - 1)
    counts = np.bincount(idx, minlength=nbin)
    centers = (np.arange(nbin) + 0.5) * bin_size
    return centers, counts / bin_size


def rolling_success(flags, window):
    flags = np.asarray(flags, dtype=float)
    k = max(1, min(window, len(flags)))
    kernel = np.ones(k) / k
    return np.convolve(flags, kernel, mode="valid"), k

# 绘图
def plot_cpu_memory(rows, t0, outdir):
    if not rows:
        return
    ts = np.array([float(r["timestamp"]) for r in rows]) - t0
    cpu = np.array([float(r["cpu_percent"]) for r in rows])
    mem = np.array([float(r["rss_mb"]) for r in rows])

    fig, ax = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
    ax[0].plot(ts, cpu, lw=0.9, color="tab:red")
    ax[0].axhline(cpu.mean(), ls="--", lw=0.8, color="gray",
                  label=f"均值 = {cpu.mean():.1f}%")
    ax[0].set_ylabel("CPU占用率（%）")
    ax[0].set_title("进程CPU占用率（多线程合计可超过100%）")
    ax[0].legend(loc="upper right")

    ax[1].plot(ts, mem, lw=0.9, color="tab:blue")
    ax[1].axhline(mem.mean(), ls="--", lw=0.8, color="gray",
                  label=f"均值 = {mem.mean():.1f} MB，峰值 = {mem.max():.1f} MB")
    ax[1].set_ylabel("常驻内存（MB）")
    ax[1].set_xlabel("相对时间（秒）")
    ax[1].set_title("进程常驻内存")
    ax[1].legend(loc="upper right")

    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "01_cpu_memory.png"))
    plt.close(fig)


def plot_timing_stats(durs, outdir):
    if not durs:
        return
    metrics = [m for m in durs if len(durs[m][1]) > 0]
    if not metrics:
        return

    means = [np.mean(durs[m][1]) for m in metrics]
    p95s = [np.percentile(durs[m][1], 95) for m in metrics]
    maxs = [np.max(durs[m][1]) for m in metrics]

    x = np.arange(len(metrics))
    w = 0.26
    fig, ax = plt.subplots(figsize=(max(8, 2.4 * len(metrics)), 4.5))
    ax.bar(x - w, means, w, label="均值", color="tab:blue")
    ax.bar(x, p95s, w, label="P95", color="tab:orange")
    ax.bar(x + w, maxs, w, label="最大值", color="tab:red", alpha=0.75)
    for i, (m, p) in enumerate(zip(means, p95s)):
        ax.text(i - w, m, f"{m:.1f}", ha="center", va="bottom", fontsize=8)
        ax.text(i, p, f"{p:.1f}", ha="center", va="bottom", fontsize=8)
    ax.set_xticks(x)
    ax.set_xticklabels([metric_label(m) for m in metrics], fontsize=9)
    ax.set_ylabel("时间（毫秒）")
    ax.set_title("耗时与发布周期统计（发布周期不等于计算耗时）")
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "02_timing_stats.png"))
    plt.close(fig)


def plot_timing_series(durs, t0, outdir):
    metrics = [m for m in durs if len(durs[m][1]) > 0]
    if not metrics:
        return
    fig, axes = plt.subplots(len(metrics), 1,
                             figsize=(11, 2.6 * len(metrics)), sharex=True)
    if len(metrics) == 1:
        axes = [axes]
    for ax, m in zip(axes, metrics):
        ts, d = durs[m]
        ax.plot(ts - t0, d, lw=0.8, marker=".", ms=2, color="tab:purple")
        ax.axhline(np.mean(d), ls="--", lw=0.8, color="gray",
                   label=f"均值 = {np.mean(d):.2f} ms")
        ax.set_ylabel("ms")
        ax.set_title(metric_label(m), fontsize=10)
        ax.legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("相对时间（秒）")
    fig.suptitle("耗时与发布周期时序", y=1.0)
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "03_timing_series.png"))
    plt.close(fig)


def plot_timing_hist(durs, outdir):
    metrics = [m for m in durs if len(durs[m][1]) > 1]
    if not metrics:
        return
    n = len(metrics)
    cols = min(3, n)
    rows = int(np.ceil(n / cols))
    fig, axes = plt.subplots(rows, cols, figsize=(4.2 * cols, 3.4 * rows))
    axes = np.atleast_1d(axes).ravel()
    for ax, m in zip(axes, metrics):
        d = durs[m][1]
        ax.hist(d, bins=min(40, max(8, len(d) // 3)),
                color="teal", alpha=0.8, edgecolor="black", lw=0.3)
        ax.axvline(np.mean(d), color="tab:red", ls="--", lw=1,
                   label=f"均值 {np.mean(d):.2f}")
        ax.axvline(np.percentile(d, 95), color="tab:orange", ls=":", lw=1,
                   label=f"P95 {np.percentile(d, 95):.2f}")
        ax.set_title(metric_label(m), fontsize=10)
        ax.set_xlabel("时间（毫秒）")
        ax.set_ylabel("数量")
        ax.legend(fontsize=7)
    for ax in axes[len(metrics):]:
        ax.axis("off")
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "04_timing_hist.png"))
    plt.close(fig)


def plot_control_freq(rows, t0, outdir):
    ts = sorted(float(r["timestamp"]) for r in rows)
    if len(ts) < 3:
        return
    centers, rate = binned_rate(ts, 1.0)
    dt = np.diff(ts)
    dt = dt[dt > 0]
    if not len(dt):
        return
    inst = 1.0 / dt

    fig, ax = plt.subplots(1, 2, figsize=(12, 4))
    ax[0].plot(centers, rate, lw=1.0, color="tab:green")
    ax[0].axhline(np.mean(rate), ls="--", lw=0.8, color="gray",
                  label=f"均值 = {np.mean(rate):.2f} Hz")
    ax[0].set_xlabel("相对时间（秒）")
    ax[0].set_ylabel("频率（Hz）")
    ax[0].set_title("控制指令频率（每秒统计）")
    ax[0].legend()

    ax[1].hist(inst, bins=min(50, max(10, len(inst) // 5)),
               color="tab:olive", alpha=0.85, edgecolor="black", lw=0.3)
    ax[1].axvline(np.mean(inst), color="tab:red", ls="--", lw=1,
                  label=f"均值 {np.mean(inst):.2f} Hz")
    ax[1].axvline(np.percentile(inst, 5), color="tab:orange", ls=":", lw=1,
                  label=f"P5 {np.percentile(inst, 5):.2f} Hz")
    ax[1].set_xlabel("瞬时频率（Hz）")
    ax[1].set_ylabel("数量")
    ax[1].set_title("控制指令瞬时频率分布")
    ax[1].legend(fontsize=8)

    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "05_control_freq.png"))
    plt.close(fig)


def plot_planning(planning_rows, outdir):
    if not planning_rows:
        return
    planning_rows = sorted(planning_rows, key=lambda r: float(r["timestamp"]))
    ts = np.array([float(r["timestamp"]) for r in planning_rows])
    flags = np.array([int(r["success"]) for r in planning_rows], dtype=float)
    t0 = ts[0]

    window = max(3, min(20, len(flags) // 5))
    roll, k = rolling_success(flags, window)
    roll_ts = ts[k - 1:] - t0

    ok = int(flags.sum())
    fail = len(flags) - ok

    fig, ax = plt.subplots(1, 2, figsize=(12, 4))
    ax[0].plot(roll_ts, roll * 100, lw=1.4, color="tab:blue")
    ax[0].axhline(flags.mean() * 100, ls="--", lw=0.9, color="tab:red",
                  label=f"总体 = {flags.mean()*100:.1f}%")
    ax[0].set_ylim(0, 105)
    ax[0].set_xlabel("首次尝试后的时间（秒）")
    ax[0].set_ylabel("成功率（%）")
    ax[0].set_title(f"规划滚动成功率（窗口={k}）")
    ax[0].legend()

    ax[1].pie([ok, fail], labels=[f"成功（{ok}）", f"失败（{fail}）"],
              autopct="%1.1f%%", colors=["tab:green", "tab:red"],
              startangle=90, wedgeprops={"edgecolor": "white"})
    ax[1].set_title(f"规划成功占比（样本={len(flags)}）")
    ax[1].grid(False)

    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "06_planning.png"))
    plt.close(fig)


def plot_replan(rows, outdir):
    ts = sorted(float(r["timestamp"]) for r in rows)
    if len(ts) < 2:
        return
    t0 = ts[0]
    centers, rate = binned_rate(ts, 1.0)

    fig, ax = plt.subplots(figsize=(11, 3.8))
    ax.bar(centers, rate, width=1.0, color="tab:brown", alpha=0.8)
    ax.axhline(np.mean(rate), ls="--", lw=0.9, color="tab:red",
               label=f"均值 = {np.mean(rate):.2f} Hz")
    ax.set_xlabel("首次重规划后的时间（秒）")
    ax.set_ylabel("重规划频率（Hz）")
    ax.set_title(f"重规划触发频率（共{len(ts)}次）")
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(outdir, "07_replan_freq.png"))
    plt.close(fig)

def pose_matrix(row, prefix=""):
    values = np.array([float(row[prefix+k]) for k in ("x","y","z","qx","qy","qz","qw")])
    if not np.isfinite(values).all():
        raise ValueError("nonfinite pose")
    q = values[3:]
    if np.linalg.norm(q) < 1e-9:
        raise ValueError("zero quaternion")
    x,y,z,w = q / np.linalg.norm(q)
    T = np.eye(4)
    T[:3,:3] = [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
               [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
               [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    T[:3,3] = values[:3]
    return T


def pose_error(reference, estimate):
    delta = np.linalg.inv(reference) @ estimate
    return (float(np.linalg.norm(delta[:3,3])),
            float(np.degrees(np.arccos(np.clip((np.trace(delta[:3,:3])-1)/2,-1,1)))))


def stats(values):
    v = np.asarray(values, dtype=float)
    v = v[np.isfinite(v)]
    if not len(v):
        return {"samples": 0}
    return {"samples": len(v), "mean": float(v.mean()), "rmse": float(np.sqrt(np.mean(v*v))), "mse": float(np.mean(v*v)),
            "p95": float(np.percentile(v,95)), "max": float(v.max()), "final": float(v[-1])}


def analyze_localization(data, outdir, world_to_map=None, rpe_seconds=1.0, max_gap=0.3):
    result = {"status_counts": {}, "notes": [
        "Point-LIO漂移：同时间base_link位姿，首次SE(3)对齐，仅去除初始坐标差，不做全轨迹拟合。",
        "global漂移来自map->base_link（GICP+LIO整链），不能归因为GICP单独误差。",
        "GICP normalized_score是算法配准代价，不是米制RMSE；TF存在不代表配准成功。",
        "Point-LIO没有输出点面残差loss；performance仅提供更新失败率和有效特征数。",
        "无world_to_map时不计算全局绝对误差，避免把world/map原点差当漂移。"]}
    for row in data["localization"]:
        key = row.get("status", "unknown")
        result["status_counts"][key] = result["status_counts"].get(key,0)+1
    world_map = None
    if world_to_map is not None:
        from scipy.spatial.transform import Rotation
        world_map = np.eye(4)
        world_map[:3,:3] = Rotation.from_euler("xyz", world_to_map[3:]).as_matrix()
        world_map[:3,3] = world_to_map[:3]
    errors = []
    for source in ("lio", "global"):
        alignment = None
        history = []
        history_stamps = []
        rows = []
        invalid = 0
        path_length = 0.0
        frame_pair = None
        for row in data["localization"]:
            try:
                stamp = float(row["stamp"])
                truth, est = pose_matrix(row,"truth_"), pose_matrix(row,source+"_")
                if not np.isfinite(stamp):
                    raise ValueError("nonfinite stamp")
                pair = (row.get("truth_frame"), row.get("truth_child"))
                if history and (stamp <= history[-1][0] or pair != frame_pair):
                    raise ValueError("clock reset/duplicate or frame changed; split recording")
            except (KeyError, ValueError, TypeError):
                invalid += 1
                continue
            frame_pair = pair
            if alignment is None:
                alignment = truth @ np.linalg.inv(est)
            if history:
                path_length += float(np.linalg.norm(truth[:3,3]-history[-1][1][:3,3]))
            position, angle = pose_error(truth, alignment @ est)
            e = {"source":source,"stamp":stamp,"drift_m":position,"rotation_error_deg":angle,
                 "rpe_m":"","rpe_rotation_deg":"","absolute_m":"","absolute_rotation_deg":""}
            # Fixed time horizon; exclude gaps instead of comparing arbitrary adjacent frames.
            if history:
                j = bisect.bisect_left(history_stamps, stamp-rpe_seconds)
                candidates = [history[k] for k in (j-1,j) if 0 <= k < len(history)]
                if candidates:
                    old_t,old_truth,old_est = min(candidates,key=lambda h:abs(stamp-h[0]-rpe_seconds))
                    if abs(stamp-old_t-rpe_seconds) <= max_gap:
                        e["rpe_m"],e["rpe_rotation_deg"] = pose_error(
                            np.linalg.inv(old_truth)@truth, np.linalg.inv(old_est)@est)
            if source == "global" and world_map is not None:
                e["absolute_m"],e["absolute_rotation_deg"] = pose_error(world_map@truth,est)
            history.append((stamp,truth,est))
            history_stamps.append(stamp)
            rows.append(e)
        fields = ("drift_m","rotation_error_deg","rpe_m","rpe_rotation_deg","absolute_m","absolute_rotation_deg")
        result[source] = {k:stats([r[k] for r in rows if r[k] != ""]) for k in fields}
        result[source].update(invalid_or_unavailable=invalid, matched=len(rows), truth_path_m=path_length)
        result[source]["final_drift_percent"] = rows[-1]["drift_m"]/path_length*100 if rows and path_length>1e-6 else None
        errors.extend(rows)
    if errors:
        fig,axes=plt.subplots(3,1,figsize=(11,9),sharex=True)
        t0=min(r["stamp"] for r in errors)
        for source in ("lio","global"):
            rows=[r for r in errors if r["source"]==source]
            for ax,key,label in zip(axes,["drift_m","rotation_error_deg","rpe_m"],["初始对齐后漂移（米）","姿态误差（度）",f"{rpe_seconds:g}秒相对位移误差（米）"]):
                valid=[r for r in rows if r[key] != ""]
                ax.plot([r["stamp"]-t0 for r in valid],[r[key] for r in valid],label={"lio":"Point-LIO", "global":"GICP与LIO整链"}[source])
                ax.set_ylabel(label);ax.legend()
        axes[-1].set_xlabel("首个匹配样本后的传感器时间（秒）")
        fig.tight_layout();fig.savefig(os.path.join(outdir,"08_localization_drift.png"));plt.close(fig)
    gicp={}
    for key in ("raw_score","normalized_score","inlier_ratio","overlap_ratio","initial_dxy","initial_dyaw"):
        values=[]
        for r in data["gicp"]:
            try: values.append(float(r[key]))
            except (KeyError,ValueError,TypeError): pass
        gicp[key]=stats(values)
    gicp["attempts"]=len(data["gicp"])
    for key in ("converged","quality_accepted","initial_guard_accepted","stability_accepted","localized"):
        flags=[r[key]=='1' for r in data["gicp"] if r.get(key) in ('0','1')]
        gicp[key+"_rate"]=sum(flags)/len(flags) if flags else None
    result["gicp_registration"]=gicp
    if data["gicp"]:
        fig,axes=plt.subplots(2,1,figsize=(11,6))
        for ax,keys in zip(axes,[("normalized_score",),("inlier_ratio","overlap_ratio")]):
            for key in keys:
                values=[]
                for r in data["gicp"]:
                    try: values.append(float(r.get(key,"nan")))
                    except (ValueError,TypeError): values.append(np.nan)
                ax.plot(values,marker=".",label={"normalized_score":"归一化配准代价", "inlier_ratio":"内点率", "overlap_ratio":"重叠率"}.get(key,key))
            ax.legend();ax.set_xlabel("配准尝试序号（含被拒绝候选）")
        fig.tight_layout();fig.savefig(os.path.join(outdir,"09_gicp_registration.png"));plt.close(fig)
    perf=data["lio_performance"]
    def total(key):
        return sum(float(r[key]) for r in perf if r.get(key) and np.isfinite(float(r[key])))
    attempts=total("pose_update_attempt_count")
    result["lio_updates"]={"frames":len(perf),"attempts":attempts,
        "failure_rate":total("pose_update_failure_count")/attempts if attempts else None,
        "effective_feature_points":stats([float(r["effective_feature_points"]) for r in perf if r.get("effective_feature_points")])}
    stamps=[float(r["stamp"]) for r in data["lio_odometry"] if r.get("stamp")]
    result["lio_odom_gap_seconds"]=stats([b-a for a,b in zip(stamps,stamps[1:]) if b>a])
    result["rpe_seconds"]=rpe_seconds
    result["world_to_map_xyz_rpy"]=world_to_map
    return result


def metric_label(name):
    return {"frontend_path_interval":"前端路径发布周期", "optimized_path_interval":"优化路径发布周期",
            "frontend_search":"前端搜索", "minco_optimization":"MINCO优化耗时",
            "rogmap_update":"ROGMap更新", "rogmap_update_interval":"ROGMap发布周期"}.get(name,name)


def table_image(title, rows, outdir, filename):
    fig, ax = plt.subplots(figsize=(12, max(3, .38*len(rows)+1.5)))
    ax.axis("off");ax.set_title(title, pad=18)
    table=ax.table(cellText=rows,colLabels=["指标","数值"],loc="center",cellLoc="left",colWidths=[.68,.32])
    table.auto_set_font_size(False);table.set_fontsize(10);table.scale(1,1.5)
    fig.tight_layout();fig.savefig(os.path.join(outdir,filename));plt.close(fig)


def render_plots(data, outdir, world_to_map=None, rpe_seconds=1.0, tolerance=.15):
    os.makedirs(outdir, exist_ok=True)
    host, processes = data.get("host_resources",[]), data.get("process_resources",[])
    if host:
        fig,axes=plt.subplots(2,2,figsize=(13,7))
        for col,rows,title in [(0,host,"整机"),(1,processes,"所选导航进程合计")]:
            if rows:
                t=np.array([float(r["timestamp"]) for r in rows]);t-=t[0]
                for ax,key,label in zip(axes[:,col],["cpu_percent","rss_mb"],["CPU占用率（%）","内存（MB）"]):
                    ax.plot(t,[r[key] for r in rows]);ax.set_ylabel(label);ax.set_xlabel("采集时间（秒）")
                axes[0,col].set_title(title + ("（多核可超过100%）" if col else "（全核归一化）"))
                axes[1,col].set_title("已用内存（总量－可用）" if col==0 else "RSS之和（共享页可能重复计入）")
                if col and not any(r.get("process_count",0) for r in rows):
                    axes[0,col].text(.5,.5,"未发现导航进程",transform=axes[0,col].transAxes,ha="center")
        fig.tight_layout();fig.savefig(os.path.join(outdir,"01_cpu_memory.png"));plt.close(fig)
    elif data["cpu_mem"]:
        plot_cpu_memory(data["cpu_mem"],float(data["cpu_mem"][0]["timestamp"]),outdir)
    else:
        table_image("资源采样",[["CPU与内存","未采集（历史数据不可补测）"]],outdir,"01_cpu_memory.png")
    t0=collect_timestamps(data);durs=timing_durations(data["timing"])
    plot_timing_stats(durs,outdir);plot_timing_series(durs,t0,outdir);plot_timing_hist(durs,outdir)
    plot_control_freq(data["control"],t0,outdir);plot_planning(data["planning"],outdir);plot_replan(data["replan"],outdir)
    loc=analyze_localization(data,outdir,world_to_map,rpe_seconds,tolerance)
    def value(v):
        return "无数据" if v is None else f"{v:.6g}"
    rows=[]
    for source,label in [("lio","Point-LIO"),("global","GICP与LIO整链")]:
        r=loc[source];rows.append([label+"有效位姿样本",str(r["matched"])])
        for metric,name in [("drift_m","初始对齐漂移（米）"),("rpe_m","相对位移误差（米）"),("rotation_error_deg","姿态误差（度）"),("absolute_m","全局绝对误差（米）")]:
            for stat,cn in [("rmse","均方根"),("p95","95%分位"),("max","最大")]:
                rows.append([label+" "+name+cn,value(r[metric].get(stat))])
    rows += [["LIO更新尝试次数",value(loc["lio_updates"]["attempts"])],
             ["LIO更新失败比例",value(loc["lio_updates"]["failure_rate"])]]
    rows += [["LIO有效特征点均值", value(loc["lio_updates"]["effective_feature_points"].get("mean"))],
             ["LIO点面残差loss", "现有接口未提供"],
             ["LIO里程计发布间隔均值（秒）", value(loc["lio_odom_gap_seconds"].get("mean"))]]
    for k,v in loc["status_counts"].items():rows.append([{"ok":"完整TF样本","lio_tf_missing":"局部TF缺失","global_tf_missing":"全局TF缺失","invalid_truth":"真值无效"}.get(k,k),str(v)])
    table_image("定位误差统计（首次刚体对齐；整链误差非GICP单独误差）",rows,outdir,"10_localization_table.png")
    g=loc["gicp_registration"];rows=[["配准尝试次数",str(g["attempts"])]]
    for k,label in [("normalized_score","归一化配准代价（非米制误差）"),("inlier_ratio","内点率"),("overlap_ratio","重叠率"),("initial_dxy","初始位置修正量（米）")]:
        rows.append([label+"均值",value(g[k].get("mean"))])
    for k,label in [("converged","收敛"),("quality_accepted","配准质量通过"),("initial_guard_accepted","初始位姿门限通过"),("stability_accepted","稳定性通过"),("localized","完成定位")]:
        v=g[k+"_rate"];rows.append([label+"比例","无数据" if v is None else f"{v*100:.2f}%"])
    table_image("GICP配准统计（包含被拒绝候选）",rows,outdir,"11_gicp_table.png")


# 主流程
def main():
    ap = argparse.ArgumentParser(description="导航算法性能分析出图")
    ap.add_argument("--indir", default="./perf_out", help="采集数据目录")
    ap.add_argument("--outdir", default="./perf_plots", help="图表输出目录")
    ap.add_argument("--world-to-map", type=float, nargs=6, metavar=("X","Y","Z","ROLL","PITCH","YAW"),
                    help="显式T_map_world，旋转单位rad；不提供则不计算全局绝对误差")
    ap.add_argument("--rpe-seconds", type=float, default=1.0)
    ap.add_argument("--rpe-tolerance", type=float, default=0.15)
    args = ap.parse_args()
    if args.rpe_seconds <= 0 or not 0 <= args.rpe_tolerance < args.rpe_seconds:
        ap.error("RPE horizon必须正数，tolerance必须非负且小于horizon")

    os.makedirs(args.outdir, exist_ok=True)
    data = load_all(args.indir)

    if not any([data["cpu_mem"], data["timing"], data["control"],
                data["planning"], data["replan"], data["localization"], data["gicp"], data["lio_performance"], data["lio_odometry"]]):
        raise SystemExit(f"[ERROR] {args.indir} 下没有可用的历史 CSV；实时采集请运行 test_nav_perf.py --ros")

    render_plots(data, args.outdir, args.world_to_map, args.rpe_seconds, args.rpe_tolerance)
    print(f"[INFO] 中文图表已输出到 {args.outdir}")


if __name__ == "__main__":
    main()
