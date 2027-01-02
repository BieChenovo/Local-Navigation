#!/usr/bin/env python3
"""Interactive Go2-1 mode 3 terminal. Only the operator submits a line."""
import argparse
import json
import math
import os
from pathlib import Path as FilePath
import queue
import re
import sys
import termios
import threading
import time

from scan_goal_geometry import reference_path

MASTER = "http://100.124.246.122:11311"
EXECUTOR = "/go2_navigation_executor"
TURN = "/scan_navigation/turn"
GOAL = "/scan_navigation/goal"
ROUTE = "/scan_navigation/waypoints"
STATUS = "/scan_navigation/status"
FEEDBACK = "/scan_navigation/feedback"
NUMBER = r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?"
SEP = r"(?:\s*,\s*|\s+)"
TRIPLE = re.compile(SEP.join([f"({NUMBER})"] * 3))


def parse_turn(line):
    match = re.fullmatch(r"turn\s+(" + NUMBER + r")", line.strip(), re.I)
    if not match:
        raise ValueError("原地转向格式为 turn 角度，正数左转，负数右转。")
    degrees = float(match.group(1))
    if not 3 < abs(degrees) <= 360:
        raise ValueError("转角绝对值须大于 3° 且不超过 360°。")
    return math.radians(degrees)


def turn_reason(reason):
    match = re.fullmatch(r"turn blocked: (.+) at world yaw (\d+) deg", reason)
    if match:
        obstacle, heading = match.groups()
        description = {"collision": "预计机身与障碍物重叠", "unobserved area": "扫掠区域观测不足",
                       "outside map": "扫掠区域超出地图"}.get(obstacle, obstacle)
        return f"{description}（机身 world 航向 {heading}°）。"
    return {"stale map or body pose": "转向地图或机身位姿已过期。",
            "stale SCAN turn map receipt": "转向图接收超时。",
            "invalid SCAN turn map": "转向图坐标系、数据格式或接收时间异常。",
            "invalid map or body timestamp": "图内点云或机身位姿时间戳无效。",
            "turn expired before precheck": "请求在 2 秒有效期内未通过静止预检。",
            "no fresh post-switch feedback": "接管后 0.5 秒内未取得有效的新反馈或转向图。",
            "not stationary before turn": "机身未静止。",
            "missing SCAN turn map": "未收到 SCAN 转向地图。",
            "stale LIO or cloud for turn": "LIO 或点云已过期。",
            "turn cancelled": "已取消本次转向。",
            "executor busy": "执行器正在处理其他任务。"}.get(reason, reason)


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


def feedback_text(event):
    if event['event'] == 'tracking_failure':
        label = {'bounds': '超出实验区域', 'radius': '超出指定起点半径',
                 'odom_jump': '定位跳变或采集时间异常', 'off_path': '持续偏离轨迹',
                 'no_progress': '长时间没有路径进展', 'invalid_curve': '跟踪曲线无效'}[event['kind']]
        if event['kind'] == 'no_progress' and event.get('tracking', {}).get('progress_mode') == 'heading':
            label = '对准航向时长时间没有转动进展'
        recoverable = (event['kind'] in ('off_path', 'no_progress')
                       and event.get('recoverable', True) is True
                       and event['release_confirmed'] is not False)
        if recoverable:
            line = f"[WARN] 本次目标未完成，{label}。{event['reason']}"
        else:
            line = f"[ERROR] 本次导航中止，{label}。{event['reason']}"
        if event['release_confirmed'] is True:
            line += " SDK 已确认停止并恢复遥控。"
        elif event['release_confirmed'] is False:
            line += " 停止或遥控恢复未确认，请立即人工接管。"
        return line
    xy, z = event['xy_m'], event['z_m']
    if not all(math.isfinite(v) and v >= 0 for v in (xy, z)):
        raise ValueError("invalid offsets")
    errors = f"XY {xy:.3f} m，Z {z:.3f} m"
    if event['event'] == 'start_offset':
        return f"[WARN] 轨迹 {event['traj_id']} 起点偏差超限，{errors}。继续跟踪。"
    if event['event'] != 'arrival':
        raise ValueError("unknown event")
    target = "回退终点" if event['adjusted'] else "终点"
    if event['result'] == 'reached':
        line = f"[INFO] 已到达{target}，{errors}。"
    elif event['result'] == 'not_reached':
        line = f"[WARN] 轨迹已到期，未到达{target}，{errors}。本次任务失败。"
    else:
        raise ValueError("unknown result")
    if not event['check_goal_height']:
        line += "Z 仅记录。"
    if event['release_confirmed'] is True:
        line += " SDK 已确认停止并恢复遥控。"
    elif event['release_confirmed'] is False:
        line += " [ERROR] 停止或恢复遥控未确认，请立即人工接管。"
    return line


def message_for(points, stamp):
    # The executor alone prepends the start and handles the body-height offset.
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
        self.session = self.executor_settings()
        rospy.init_node("scan_goal_terminal", anonymous=True, disable_signals=True)
        self.states = queue.Queue()
        self.goal_stamp = None
        self.result_received = threading.Event()
        self.feedback = rospy.Subscriber(FEEDBACK, String, self.on_feedback, queue_size=20)
        self.status = rospy.Subscriber(STATUS, String, self.on_status, queue_size=20)
        # Synchronous, non-latched writes. Never replay a goal after a reconnect.
        self.pubs = {topic: rospy.Publisher(topic, kind, queue_size=None, latch=False)
                     for topic, kind in ((GOAL, PoseStamped), (ROUTE, Path))}
        self.label = "实机·回车后可能立即运动" if self.session[1] else "影子·仅预演"
        print(self.label, "到达判断", "XYZ" if self.session[2] else "XY")
        print("退出输入端不会停止 XYZ 任务。异常时用遥控器接管，另一个终端可请求 rosservice call /scan_navigation/stop")
        self.wait_idle(initial=True)

    def executor_settings(self, topic=None):
        m = self.master
        uri = m.lookupNode(EXECUTOR)
        motion = m.getParam(EXECUTOR + "/enable_motion")
        height = m.getParam(EXECUTOR + "/check_goal_height")
        if type(motion) is not bool or type(height) is not bool or m.getParam("/scan_planner_node/fsm/navi_mode") != 3:
            raise RuntimeError("未确认 mode 3 和执行器配置，请检查终端①。")
        # A rosparam edit alone does not change the running SDK client or remaps.
        publishers, subscribers, _ = m.getSystemState()
        pubs, subs = dict(publishers), dict(subscribers)
        cmd, shadow = "/scan_navigation/cmd_vel", "/scan_navigation/shadow_cmd_vel"
        expected, other = (cmd, shadow) if motion else (shadow, cmd)
        if (EXECUTOR not in subs.get(expected, []) or EXECUTOR in subs.get(other, [])
                or "/closed_loop_controller" not in pubs.get(expected, [])):
            raise RuntimeError("执行器与控制器的速度话题和模式不一致，或终端①仍在启动。")
        if topic and EXECUTOR not in subs.get(topic, []):
            raise RuntimeError("执行器未订阅目标话题，本行未发送。")
        return uri, motion, height

    def on_status(self, msg):
        if msg._connection_header.get("callerid") == EXECUTOR:
            self.states.put(msg.data)

    def on_feedback(self, msg):
        if msg._connection_header.get("callerid") != EXECUTOR or self.goal_stamp is None:
            return
        try:
            event = json.loads(msg.data)
            if event['goal_stamp'] != self.goal_stamp:
                return
            line = feedback_text(event)
        except (KeyError, TypeError, ValueError, OverflowError):
            return
        print(line, flush=True)
        if event['event'] in ('arrival', 'tracking_failure'):
            self.result_received.set()

    def wait_idle(self, initial=False):
        deadline = time.monotonic() + (5 if initial else 120)
        tracking = False
        while not self.ros.is_shutdown() and (deadline is None or time.monotonic() < deadline):
            try:
                phase = self.states.get(timeout=.25)
            except queue.Empty:
                if not initial and not self.status.get_num_connections():
                    break
                continue
            if phase == "tracking":
                tracking = True
                # Keep listening even for long multi-segment missions.
                deadline = None
            elif phase == "releasing":
                deadline = time.monotonic() + 120
            # Status and feedback use independent ROS connections. Allow a
            # late result to print before drawing the next input prompt.
            if phase == "waiting" and tracking and not self.result_received.wait(.5):
                print("[WARN] 未收到本次到达结果，请查看终端①的记录。", flush=True)
            print("执行器", phase, flush=True)
            if phase == "waiting":
                return
            if phase == "stopped":
                if tracking:
                    self.result_received.wait(.5)
                break
            if initial:
                raise RuntimeError("已有任务，请待执行器回到 waiting 再打开输入端。")
        raise RuntimeError("未确认执行器空闲，请检查终端①和实际状态。不要重复发送。")

    def submit_turn(self, angle):
        # A new SSH terminal may have sourced only Noetic.
        devel = FilePath(__file__).resolve().parents[1] / "devel/lib/python3/dist-packages"
        if str(devel) not in sys.path:
            sys.path.insert(0, str(devel))
        import actionlib
        from actionlib_msgs.msg import GoalStatus
        from scan_planner.msg import TurnAction, TurnGoal

        if not hasattr(self, "turn_client"):
            self.turn_client = actionlib.SimpleActionClient(TURN, TurnAction)
        client = self.turn_client
        if not client.wait_for_server(self.ros.Duration(3.)):
            raise RuntimeError("未连接转向接口，请检查编译版本和 enable_turn。")
        if (self.executor_settings(TURN + "/goal") != self.session or
                self.status.get_num_connections() != 1 or not self.states.empty()
                or self.ros.is_shutdown()):
            raise RuntimeError("执行器会话或任务状态发生变化，本行未发送。")
        done = threading.Event()

        def progress(msg):
            print(f"已转 {math.degrees(msg.rotated_rad):+.1f}°，"
                  f"剩余 {math.degrees(msg.remaining_rad):+.1f}°，"
                  f"指令 {msg.angular_velocity:+.2f} rad/s", flush=True)

        request = TurnGoal(angle_rad=angle, enable_motion=self.session[1])
        print(f"相对转向 {math.degrees(angle):+.1f}°，Ctrl+C 可请求取消本次转向。", flush=True)
        try:
            client.send_goal(request, done_cb=lambda *_: done.set(), feedback_cb=progress)
            while not done.wait(.2):
                if self.ros.is_shutdown() or not self.status.get_num_connections():
                    raise RuntimeError("转向连接中断，请立即确认机器人状态并人工接管。")
        except KeyboardInterrupt:
            client.cancel_goal()
            if not done.wait(3.):
                raise RuntimeError("未确认转向已取消，请立即人工接管。")
        result = client.get_result()
        if result is None:
            raise RuntimeError("未收到转向结果，请核对机器人状态。")
        if result.preview_only:
            print("影子预检通过，未连接 SDK，未执行转向。")
        elif not result.control_acquired:
            print("预检未通过，未接管运动控制。", turn_reason(result.reason), flush=True)
        else:
            print("转向完成。" if result.success else "转向中止。" + turn_reason(result.reason),
                  f"累计 {math.degrees(result.rotated_rad):+.1f}°，"
                  f"剩余 {math.degrees(result.final_error_rad):+.1f}°。", flush=True)
        if result.control_acquired:
            if not result.release_confirmed:
                raise RuntimeError("未确认停车或遥控恢复，请立即人工接管。")
            print("SDK 已确认停止并恢复遥控。", flush=True)
        # Diagnostics travel with this action's terminal status, not a separate
        # topic whose last sample might belong to an earlier turn.
        text = client.get_goal_status_text()
        prefix = result.reason + "\n"
        if isinstance(text, str) and text.startswith(prefix):
            print(text[len(prefix):], flush=True)
        # Action rejection does not change the task state or generate an idle event.
        if client.get_state() != GoalStatus.REJECTED:
            self.wait_idle()


    def submit(self, points):
        topic = topic_for(points)
        pub = self.pubs[topic]
        deadline = time.monotonic() + 2
        while (not pub.get_num_connections() or not self.feedback.get_num_connections()) and time.monotonic() < deadline:
            time.sleep(.05)
        if (self.executor_settings(topic) != self.session or not pub.get_num_connections()
                or self.status.get_num_connections() != 1
                or self.feedback.get_num_connections() != 1
                or not self.states.empty() or self.ros.is_shutdown()):
            raise RuntimeError("执行器连接、配置或任务状态发生变化，本行未发送。请重新打开输入端。")
        # Generate a fresh stamp only after connection and mode checks.
        stamp = self.ros.Time.now()
        self.result_received.clear()
        self.goal_stamp = stamp.to_sec()
        try:
            pub.publish(message_for(points, stamp))
            print(f"已提交 {len(points)} 点至 {topic}，等待执行器处理。", flush=True)
            self.wait_idle()
        finally:
            self.goal_stamp = None


def main():
    parser = argparse.ArgumentParser(description="Go2-1 单点、多点导航与相对转向输入端")
    parser.add_argument("--dry-run", action="store_true", help="只解析输入，不连接 ROS")
    args = parser.parse_args()
    if not args.dry_run and not sys.stdin.isatty():
        parser.error("提交任务请使用交互终端，离线检查可加 --dry-run。")
    client = None if args.dry_run else Terminal()
    label = client.label if client else "离线·不发送"
    print("world 地面或踏面坐标，单位 m。单点 x y z，多点 x1 y1 z1 ; x2 y2 z2。q 退出。")
    print("相对转向 turn 角度，左正右负，3° < 绝对值 ≤ 360°。影子模式仅检查扫掠空间。")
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
            turn = line.lower().startswith("turn")
            if turn:
                angle = parse_turn(line)
            else:
                points = parse_points(line)
        except ValueError as exc:
            print("未发送。", exc)
            continue
        if turn:
            if client:
                client.submit_turn(angle)
            else:
                print(TURN, "relative", angle, "rad")
        elif client:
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
