"""管理一轮实机探索的子进程。check 只读取配置，不加载 ROS。"""
import argparse
import asyncio
import datetime
import ipaddress
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
from time import monotonic, sleep
import xmlrpc.client

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
FIELDS = ("vehicle_length", "vehicle_width", "vehicle_height", "sensor_height",
          "sensor_offset_x", "sensor_offset_y", "camera_offset_z", "linear_limit", "angular_limit")
HEAD_FIELDS = ("initial_head_yaw", "head_offset_x", "head_offset_y")
EXTRA = ("/stop", "/trial/raw_target", "/trial/terrain_scan", "/chassis/session", "/chassis/permit",
         "/sensor_coverage_planner/local_path", "/sensor_coverage_planner/global_path",
         "/Odometry", "/cloud_registered", "/livox/lidar", "/livox/imu")


def launch_args(cfg):
    host = ipaddress.IPv4Address(str(cfg["chassis_ip"]))
    for key in (*FIELDS, "sensor_yaw", "duration", *HEAD_FIELDS):
        value = cfg.get(key, 0.) if key in HEAD_FIELDS else cfg[key]
        if type(value) not in (float, int) or not math.isfinite(value):
            raise ValueError("须填写实测数值：" + key)
    for key in ("vehicle_length", "vehicle_width", "vehicle_height", "sensor_height"):
        if cfg[key] <= 0:
            raise ValueError(key + " 须大于零")
    if cfg["duration"] <= 0:
        raise ValueError("duration 须大于零")
    for key in ("linear_limit", "angular_limit"):
        if not 0 < cfg[key] <= 0.5:
            raise ValueError(key + " 超出 (0, 0.5]")
    return ["trial:=true", "enable_tare:=true", f"chassis_url:=ws://{host}:5480/",
            *(f"{key}:={float(cfg[key])}" for key in FIELDS)]


def runtime_assets(cfg):
    ws = Path(cfg["fastlio"]).expanduser()
    driver = Path.home() / "caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node"
    required = (ws / "trial01/parameters.json", ws / "build/devel/lib/fast_lio/fastlio_mapping",
                driver, HERE / "MID360_static.json", ROOT / "scripts/record_real.py")
    missing = [str(path) for path in required if not path.is_file()]
    not_executable = [str(path) for path in required[1:3] if path.is_file() and not os.access(path, os.X_OK)]
    if missing or not_executable:
        raise ValueError("上层机部署文件异常：" + "; ".join(missing + not_executable))
    return required


def validate_preflight(samples):
    if len(samples) != 5:
        raise ValueError("只读联通检查未收到 5 次 PoseSpeed")
    for index, state in enumerate(samples, 1):
        twist = state.get("twist") if isinstance(state, dict) else None
        if not isinstance(twist, dict) or not all(
                type(twist.get(key)) in (int, float) and math.isfinite(twist[key])
                for key in ("linear", "angular")):
            raise ValueError(f"第 {index} 次 PoseSpeed 没有有效速度反馈")
        if abs(twist["linear"]) > 0.02 or abs(twist["angular"]) > 0.02:
            raise ValueError(f"第 {index} 次 PoseSpeed 显示机器人仍在运动")


async def readonly_preflight(host, folder=None, *, inspect_robot=False):
    sys.path.insert(0, str(ROOT / "src/websocket_control/src"))
    from woosh_chassis.protocol import Client
    url = f"ws://{ipaddress.IPv4Address(host)}:5480/"
    queries = {}
    samples = []
    if inspect_robot:
        from query_woosh_info import head_observation, query_info
        head = asyncio.get_running_loop().run_in_executor(None, head_observation)
        queries = await query_info(url)
        queries["/joint_states"] = await head
        print("头部关节：", json.dumps(queries["/joint_states"], ensure_ascii=False), flush=True)
    async with Client(url, timeout=3.0) as client:
        for index in range(5):
            samples.append(await client.feedback())
            print(f"PoseSpeed {index + 1}/5:", json.dumps(samples[-1], ensure_ascii=False), flush=True)
            if index != 4:
                await asyncio.sleep(0.2)
    folder = folder or Path.home() / "robot_exploration_records"
    folder.mkdir(parents=True, exist_ok=True)
    report = folder / ("preflight_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S") + ".json")
    report.write_text(json.dumps({"url": url, "queries": queries, "samples": samples},
                                 ensure_ascii=False, indent=2) + "\n")
    validate_preflight(samples)
    print("只读联通与静止反馈检查通过：", report)


async def read_stop_feedback(host):
    """原控制连接已断开时，只读复核停车，不发送速度和恢复命令。"""
    sys.path.insert(0, str(ROOT / "src/websocket_control/src"))
    from woosh_chassis.protocol import Client
    try:
        async with Client(f"ws://{host}:5480/", timeout=1.5) as client:
            samples = []
            for index in range(5):
                if index:
                    await asyncio.sleep(0.12)
                samples.append(await client.feedback())
            validate_preflight(samples)
        return True
    except Exception as exc:
        print("独立停车复核失败：", exc)
        return False


class Processes:
    def __init__(self, folder):
        self.folder = folder
        self.children = {}
        self.codes = {}
        self.cancel = False

    def interrupt(self, *_):
        self.cancel = True

    def spawn(self, key, *args):
        with (self.folder / (key + ".log")).open("xb") as log:
            self.children[key] = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                                  cwd=self.folder, start_new_session=True)

    def check(self):
        for key, proc in self.children.items():
            if proc.poll() is not None:
                raise RuntimeError(f"{key} 提前退出，详见 {key}.log")

    def close(self):
        # 停车后让各节点同时收尾，录制器独立写索引，最后再关 Master。
        nodes = [key for key in reversed(self.children) if key != "core"]
        for group in (nodes, ["core"] if "core" in self.children else []):
            start = monotonic()
            for key in group:
                proc = self.children[key]
                if proc.poll() is None:
                    try:
                        os.killpg(proc.pid, signal.SIGINT)
                    except ProcessLookupError:
                        pass
            for key in group:
                proc = self.children[key]
                deadline = start + (60 if key == "record" else 9)
                try:
                    proc.wait(timeout=max(0, deadline - monotonic()))
                except subprocess.TimeoutExpired:
                    print(key, "收尾超时")
                    try:
                        os.killpg(proc.pid, signal.SIGKILL)
                    except ProcessLookupError:
                        pass
                    proc.wait()
                self.codes[key] = proc.returncode


def prepare(children, cfg, args):
    import rospy
    from trial_ros import Trial

    ws = Path(cfg["fastlio"]).expanduser().resolve()
    driver = Path.home() / "caktin_livox_ros_driver2/devel/lib/livox_ros_driver2/livox_ros_driver2_node"
    lio = ws / "build/devel/lib/fast_lio/fastlio_mapping"
    params = json.loads((ws / "trial01/parameters.json").read_text())
    params["user_config_path"] = str(HERE / "MID360_static.json")
    if os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:18439":
        raise RuntimeError("需要专用 ROS Master")
    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("127.0.0.1", 18439))
    children.spawn("core", "roscore", "-p", "18439")
    master = xmlrpc.client.ServerProxy(os.environ["ROS_MASTER_URI"])
    for _ in range(100):
        children.check()
        if children.cancel:
            raise RuntimeError("已取消启动")
        try:
            if master.hasParam("/trial", "/run_id")[2]:
                break
        except OSError:
            pass
        sleep(0.1)
    else:
        raise RuntimeError("Master 未就绪")
    rospy.init_node("cv_trial", disable_signals=True)
    for key, value in params.items():
        rospy.set_param("/" + key, value)
    trial = Trial(cfg["sensor_yaw"], cfg["sensor_offset_x"], cfg["sensor_offset_y"],
                  **{key: cfg[key] for key in HEAD_FIELDS if key in cfg})
    children.spawn("record", sys.executable, "-u", ROOT / "scripts/record_real.py", "start",
                   "--output-root", children.folder, *(v for name in EXTRA for v in ("--topic", name)))
    children.spawn("lio", lio, "/path:=/trial/fastlio_trace")
    children.spawn("driver", driver)
    if children.cancel:
        raise RuntimeError("已取消启动")
    children.spawn("launch", "roslaunch", "--wait", "--skip-log-check", "--sigint-timeout=3",
                   "--sigterm-timeout=2", ROOT / "src/websocket_control/launch/real_robot.launch", *args)
    return trial


def supervise(children, trial, duration, clock=None):
    # 实机按单调时钟计时，离线 Gazebo 回归使用仿真时钟。
    g = trial.gate
    startup_deadline = monotonic() + 120
    while not children.cancel:
        children.check()
        now = monotonic()
        stamp = clock() if clock else now
        if g.failure:
            raise RuntimeError(g.failure)
        if g.recovering and g.link_lost_at is not None:
            if now - g.link_lost_at > 10.0:
                return "底盘会话恢复等待超过 10 秒"
        if g.finished:
            return "TARE 报告探索完成"
        if g.started is not None:
            if stamp - g.started >= duration:
                return "达到时限"
            if g.mode != "auto":
                return "控制器退出自主模式：" + g.mode
        elif now >= startup_deadline:
            if g.proximity_hold:
                return "起步区域持续有近障，保持停车"
            return "等待自主模式超时" if g.bound else "未收到底盘会话或 TARE 首次规划结果"
        elif (not g.requested and g.mode == "standby" and g.session and g.planning
              and not g.proximity_hold):
            g.bound = g.session
            g.requested = True
            trial.command("resume")
            print("TARE 已生成规划，已请求自主模式")
        elif g.requested and g.mode == "auto" and not g.proximity_hold:
            g.started = stamp
            print("自主模式计时开始，时限", duration, "秒")
        sleep(0.025)
    return "收到停止请求"


def run(cfg, args):
    folder = Path.home() / "robot_exploration_records" / datetime.datetime.now().strftime("trial_%Y%m%d_%H%M%S_%f")
    folder.mkdir(parents=True)
    print("本轮目录", folder)
    os.environ.update(ROS_HOME=str(folder / "ros"), ROS_LOG_DIR=str(folder / "ros/log"))
    (folder / "ros/log").mkdir(parents=True)
    children = Processes(folder)
    report = {"config": cfg, "stopped_by_feedback": False, "codes": children.codes}
    trial = None
    try:
        # 在注册信号处理器前，systemd 的 SIGTERM 可直接终止只读预检。
        print("开始只读联通检查")
        asyncio.run(readonly_preflight(cfg["chassis_ip"], folder))
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, children.interrupt)
        trial = prepare(children, cfg, args)
        report["reason"] = supervise(children, trial, cfg["duration"])
        print(report["reason"])
    except Exception as exc:
        report["reason"] = str(exc)
        raise
    finally:
        report["stop_requested"] = bool(trial)
        report["stop_feedback_received"] = False
        try:
            if trial:
                if trial.gate.started is not None:
                    report["auto_mode_sec"] = round(
                        trial.gate.elapsed_before_recovery + monotonic() - trial.gate.started, 3)
                elif trial.gate.elapsed_before_recovery:
                    report["auto_mode_sec"] = round(trial.gate.elapsed_before_recovery, 3)
                report["stopped_by_feedback"] = trial.stop()
                if not report["stopped_by_feedback"]:
                    report["stop_recheck"] = asyncio.run(read_stop_feedback(cfg["chassis_ip"]))
                    report["stopped_by_feedback"] = report["stop_recheck"]
                report["stop_feedback_received"] = report["stopped_by_feedback"]
                if not report["stopped_by_feedback"]:
                    print("停车反馈未确认，请现场立即确认并使用物理急停")
        finally:
            children.close()
            if trial:
                from numpy.linalg import LinAlgError
                try:
                    report["mount_estimate"] = trial.heading.mount_report()
                except (ArithmeticError, ValueError, LinAlgError) as exc:
                    print("安装关系未能估计：", exc)
            report["record_exit_code"] = children.codes.get("record")
            report["active_bags"] = [str(path) for path in folder.glob("*/record.bag.active")]
            summary = next(folder.glob("*/summary.json"), None)
            report["archive_complete"] = children.codes.get("record") == 0 and summary is not None
            if report["archive_complete"]:
                data = json.loads(summary.read_text(encoding="utf-8"))
                report["motion"] = data.get("motion")
                report["single_point_paths"] = data["single_point_paths"]
                report["total_paths"] = data["message_counts"].get("/path", 0)
            (folder / "result.json").write_text(json.dumps(report, ensure_ascii=False, indent=2))
            print("收尾结果", report)
    if not report["stopped_by_feedback"] or not report["archive_complete"]:
        raise RuntimeError("请检查停车状态和归档结果")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=["check", "preflight", "run"])
    parser.add_argument("config", type=Path)
    parser.add_argument("--confirm")
    options = parser.parse_args()
    if options.action == "preflight":
        try:
            address = str(options.config)
            if options.config.is_file():
                address = json.loads(options.config.read_text())["chassis_ip"]
            asyncio.run(readonly_preflight(str(address), inspect_robot=True))
        except (ValueError, OSError, asyncio.TimeoutError, KeyError, TypeError) as error:
            parser.error("底盘只读预检失败：" + str(error))
        raise SystemExit(0)
    try:
        config = json.loads(options.config.read_text())
        arguments = launch_args(config)
    except (ValueError, OSError, KeyError, TypeError) as error:
        parser.error(str(error))
    if options.action == "check":
        try:
            assets = runtime_assets(config)
        except (ValueError, OSError, KeyError, TypeError) as error:
            parser.error(str(error))
        print("车载运行依赖通过：", *assets)
        print("配置通过：", *arguments, "时限", config["duration"], "秒")
    elif options.confirm == "AUTONOMOUS_TRIAL":
        run(config, arguments)
    else:
        parser.error("需要明确确认自主测试")
