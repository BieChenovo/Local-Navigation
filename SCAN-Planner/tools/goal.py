#!/usr/bin/env python3
"""Interactive Go2-1 mode 3 terminal. Only the operator submits a line."""
import argparse
import math
import os
import queue
import re
import sys
import termios
import time

from scan_goal_geometry import reference_path

MASTER = "http://100.124.246.122:11311"
GUARD = "/go2_nav_guard"
GOAL = "/scan_navigation/goal"
ROUTE = "/scan_navigation/waypoints"
STATUS = "/scan_navigation/status"
NUMBER = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?"
SEP = r"(?:\s*,\s*|\s+)"
TRIPLE = re.compile(SEP.join([f"({NUMBER})"] * 3))


def parse_points(line):
    parts = line.translate(str.maketrans("，；（）", ",;()")).split(";")
    if not 1 <= len(parts) <= 64:
        raise ValueError("每行最多 64 个点。")
    points = []
    for i, part in enumerate(parts, 1):
        part = part.strip()
        if part.startswith("(") and part.endswith(")"):
            part = part[1:-1].strip()
        match = TRIPLE.fullmatch(part)
        if not match:
            raise ValueError(f"第 {i} 点应为 x y z，多个点用分号分隔。")
        point = tuple(map(float, match.groups()))
        if not all(math.isfinite(x * x) for x in point):
            raise ValueError(f"第 {i} 点数值超出范围。")
        if points and math.dist(points[-1][:2], point[:2]) < .15:
            raise ValueError(f"第 {i-1} 和第 {i} 点水平间距不足 0.15 m。")
        points.append(point)
    return points


def topic_for(points):
    return GOAL if len(points) == 1 else ROUTE


def message_for(points, stamp):
    # The Guard alone prepends the start and handles the body-height offset.
    path = reference_path(dict(frame="world", ground_endpoints=points), stamp)
    return path.poses[0] if len(points) == 1 else path


def load_ros_bindings():
    # ROS message imports load NumPy. Set this before the first import so the
    # input process does not spin up a BLAS worker pool while waiting for text.
    os.environ['OPENBLAS_NUM_THREADS'] = '1'
    import rosgraph
    import rospy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Path
    from std_msgs.msg import String
    return rosgraph, rospy, PoseStamped, Path, String


class Terminal:
    def __init__(self):
        if os.environ.get("ROS_MASTER_URI", "").rstrip("/") != MASTER or os.environ.get("ROS_DISTRO") != "noetic":
            raise RuntimeError(f"请在 Go2-1 SSH 终端选择 2（Noetic），确认 ROS_MASTER_URI={MASTER}。")
        rosgraph, rospy, PoseStamped, Path, String = load_ros_bindings()

        self.ros = rospy
        self.master = rosgraph.Master("/scan_goal_terminal")
        self.session = self.guard_settings()
        rospy.init_node("scan_goal_terminal", anonymous=True, disable_signals=True)
        self.states = queue.Queue()
        self.status = rospy.Subscriber(STATUS, String, self.on_status, queue_size=20)
        # Synchronous, non-latched writes. Never replay a goal after a reconnect.
        self.pubs = {topic: rospy.Publisher(topic, kind, queue_size=None, latch=False)
                     for topic, kind in ((GOAL, PoseStamped), (ROUTE, Path))}
        self.label = "实机·回车后可能立即运动" if self.session[1] else "影子·仅预演"
        print(self.label, "到达判断", "XYZ" if self.session[2] else "XY")
        print("退出输入端不会停止任务。异常时用遥控器接管，另一个终端可请求 rosservice call /scan_navigation/stop")
        self.wait_idle(initial=True)

    def guard_settings(self, topic=None):
        m = self.master
        uri = m.lookupNode(GUARD)
        motion = m.getParam(GUARD + "/enable_motion")
        height = m.getParam(GUARD + "/check_goal_height")
        if type(motion) is not bool or type(height) is not bool or m.getParam("/scan_planner_node/fsm/navi_mode") != 3:
            raise RuntimeError("未确认 mode 3 和 Guard 配置，请检查终端①。")
        # A rosparam edit alone does not change the running SDK client or remaps.
        publishers, subscribers, _ = m.getSystemState()
        pubs, subs = dict(publishers), dict(subscribers)
        cmd, shadow = "/scan_navigation/cmd_vel", "/scan_navigation/shadow_cmd_vel"
        expected, other = (cmd, shadow) if motion else (shadow, cmd)
        if (GUARD not in subs.get(expected, []) or GUARD in subs.get(other, [])
                or "/closed_loop_controller" not in pubs.get(expected, [])):
            raise RuntimeError("Guard 与控制器的速度话题和模式不一致，或终端①仍在启动。")
        if topic and GUARD not in subs.get(topic, []):
            raise RuntimeError("Guard 未订阅目标话题，本行未发送。")
        return uri, motion, height

    def on_status(self, msg):
        if msg._connection_header.get("callerid") == GUARD:
            self.states.put(msg.data)

    def wait_idle(self, initial=False):
        deadline = time.monotonic() + (5 if initial else 120)
        while not self.ros.is_shutdown() and time.monotonic() < deadline:
            try:
                phase = self.states.get(timeout=.25)
            except queue.Empty:
                if not initial and not self.status.get_num_connections():
                    break
                continue
            print("Guard", phase, flush=True)
            if phase == "waiting":
                return
            if phase == "stopped":
                break
            if initial:
                raise RuntimeError("已有任务，请待 Guard 回到 waiting 再打开输入端。")
        raise RuntimeError("未确认 Guard 空闲，请检查终端①和实际状态。不要重复发送。")

    def submit(self, points):
        topic = topic_for(points)
        pub = self.pubs[topic]
        deadline = time.monotonic() + 2
        while not pub.get_num_connections() and time.monotonic() < deadline:
            time.sleep(.05)
        if (self.guard_settings(topic) != self.session or not pub.get_num_connections()
                or self.status.get_num_connections() != 1
                or not self.states.empty() or self.ros.is_shutdown()):
            raise RuntimeError("Guard 连接、配置或任务状态发生变化，本行未发送。请重新打开输入端。")
        # Generate a fresh stamp only after connection and mode checks.
        pub.publish(message_for(points, self.ros.Time.now()))
        print(f"已提交 {len(points)} 点至 {topic}，等待 Guard 处理。", flush=True)
        self.wait_idle()


def main():
    parser = argparse.ArgumentParser(description="Go2-1 单点 / 多点导航输入端")
    parser.add_argument("--dry-run", action="store_true", help="只解析输入，不连接 ROS")
    args = parser.parse_args()
    if not args.dry_run and not sys.stdin.isatty():
        parser.error("提交任务请使用交互终端，离线检查可加 --dry-run。")
    client = None if args.dry_run else Terminal()
    label = client.label if client else "离线·不发送"
    print("world 地面或踏面坐标，单位 m。单点 x y z，多点 x1 y1 z1 ; x2 y2 z2。q 退出。")
    while True:
        if client:
            # Discard pasted extra lines and keystrokes buffered during a trial.
            termios.tcflush(sys.stdin, termios.TCIFLUSH)
        try:
            line = input(f"[{label}] > ").strip()
        except EOFError:
            return
        if line.lower() in ("q", "quit", "exit"):
            return
        if not line:
            continue
        try:
            points = parse_points(line)
        except ValueError as exc:
            print("未发送。", exc)
            continue
        if client:
            client.submit(points)
        else:
            print(topic_for(points), "world", points)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        sys.exit("\n已退出输入端。已提交的任务不会因此停止。")
    except Exception as exc:
        sys.exit(f"输入端已退出。请核对终端①和机器人状态，勿自动重发。{exc}")
