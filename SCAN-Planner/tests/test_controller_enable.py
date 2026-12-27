#!/usr/bin/env python3
"""Test the controller gate on an isolated ROS master with synthetic inputs."""
import json
import math
import os
import signal
import socket
import subprocess
import time
from pathlib import Path


def main():
    project = Path(__file__).resolve().parents[1]
    folder = project / 'runtime/controller-enable-test'
    folder.mkdir(parents=True, exist_ok=True)
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:11337'
    os.environ['ROS_HOSTNAME'] = '127.0.0.1'
    os.environ.pop('ROS_IP', None)
    os.environ['ROS_LOG_DIR'] = str(folder / 'ros-logs')
    probe = socket.socket()
    probe.bind(('127.0.0.1', 11337))
    probe.close()

    from geometry_msgs.msg import Point, Twist
    from nav_msgs.msg import Odometry
    from scan_planner.msg import Bspline
    from std_msgs.msg import Bool
    import rospy
    import roslaunch

    # Parse both normal entry configurations without starting their nodes.
    configurations = []
    for motion in ('false', 'true'):
        configuration = roslaunch.config.ROSLaunchConfig()
        roslaunch.xmlloader.XmlLoader().load(
            str(project / 'tools/go2_navigation.launch'), configuration,
            argv=['enable_motion:=' + motion], verbose=False)
        executor = next(node for node in configuration.nodes if node.name == 'go2_navigation_executor')
        assert executor.required == (motion == 'true')
        assert configuration.params['/closed_loop_controller/require_enable'].value is True
        assert configuration.params['/scan_planner_node/manager/max_vel'].value == .90
        assert configuration.params['/scan_planner_node/optimization/max_vel'].value == .90
        for node in ('closed_loop_controller', 'go2_navigation_executor'):
            assert configuration.params[f'/{node}/max_vxy'].value == 1.0
            assert configuration.params[f'/{node}/max_vyaw'].value == 1.0
        assert configuration.params['/closed_loop_controller/heading_error_threshold'].value == .35
        assert configuration.params['/closed_loop_controller/heading_resume_threshold'].value == .26
        configurations.append({'enable_motion': motion, 'executor_required': executor.required})

    launch = folder / 'test.launch'
    launch.write_text('''<launch>
  <param name="/body_pose_topic" value="/controller_enable_test/body"/>
  <node pkg="scan_planner" type="closed_loop_controller" name="closed_loop_controller" required="true">
    <remap from="planning/bspline" to="/controller_enable_test/bspline"/>
    <remap from="cmd_vel" to="/controller_enable_test/candidate_velocity"/>
    <param name="require_enable" value="true" type="bool"/>
    <param name="time_forward" value="0.8"/>
    <param name="heading_error_threshold" value="0.35"/>
    <param name="heading_resume_threshold" value="0.26"/>
    <param name="kp_pos" value="0.8"/>
    <param name="kp_yaw" value="1.5"/>
    <param name="max_vxy" value="0.15"/>
    <param name="max_vyaw" value="1.0" type="double"/>
    <param name="finish_dist" value="0.15"/>
  </node>
</launch>
''')
    parsed = roslaunch.config.load_config_default([str(launch)], 11337, verbose=False)
    assert [node.type for node in parsed.nodes] == ['closed_loop_controller']
    process = None
    observations = []
    results = []
    output = (folder / 'launch.log').open('w')
    try:
        process = subprocess.Popen(['roslaunch', '-p', '11337', str(launch)], stdout=output,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        import xmlrpc.client
        class Transport(xmlrpc.client.Transport):
            def make_connection(self, host):
                connection = super().make_connection(host)
                connection.timeout = 1
                return connection
        master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'], transport=Transport())
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            assert process.poll() is None
            try:
                if master.getPid('/controller_enable_observer')[0] == 1:
                    break
            except Exception:
                time.sleep(.1)
        rospy.init_node('controller_enable_observer', disable_signals=True)
        subscriber = rospy.Subscriber(
            '/controller_enable_test/candidate_velocity', Twist,
            lambda message: observations.append((time.monotonic(), message)), queue_size=100)
        body_pub = rospy.Publisher('/controller_enable_test/body', Odometry, queue_size=1)
        spline_pub = rospy.Publisher('/controller_enable_test/bspline', Bspline, queue_size=1)
        gate_pub = rospy.Publisher('/scan_navigation/tracking_enabled', Bool, queue_size=1)

        def pump(duration, enabled=None, yaw=0.):
            deadline = time.monotonic() + duration
            while time.monotonic() < deadline:
                assert process.poll() is None, 'Controller unexpectedly exited'
                body = Odometry()
                body.header.stamp = rospy.Time.now()
                body.header.frame_id = 'world'
                body.pose.pose.position.z = .4
                body.pose.pose.orientation.z = math.sin(.5 * yaw)
                body.pose.pose.orientation.w = math.cos(.5 * yaw)
                body_pub.publish(body)
                if enabled is not None:
                    gate_pub.publish(enabled)
                time.sleep(.01)

        def send_curve(identifier):
            curve = Bspline()
            curve.order = 3
            curve.traj_id = identifier
            curve.start_time = rospy.Time.now()
            curve.knots = list(range(-3, 5))
            curve.pos_pts = [Point(x=float(x), y=0., z=.4) for x in (-1, 0, 1, 2)]
            spline_pub.publish(curve)

        def check(name, moving, rotating_only=None, expected_yaw_rate=None):
            messages = [message for stamp, message in observations if stamp >= time.monotonic() - .1]
            assert len(messages) >= 3, 'Missing controller output for ' + name
            speeds = [abs(message.linear.x) + abs(message.linear.y) + abs(message.angular.z)
                      for message in messages]
            assert (min(speeds) > .01 if moving else max(speeds) < 1e-9), (name, speeds)
            if rotating_only is not None:
                for msg in messages:
                    assert (math.hypot(msg.linear.x, msg.linear.y) < 1e-9) == rotating_only, name
                    assert 0. < abs(msg.angular.z) <= 1., name
                    if expected_yaw_rate is not None:
                        assert math.isclose(msg.angular.z, expected_yaw_rate, abs_tol=1e-6), name
            results.append({'case': name, 'passed': True, 'max_output': max(speeds)})

        pump(.5, False)
        assert body_pub.get_num_connections() and spline_pub.get_num_connections()
        assert gate_pub.get_num_connections()
        send_curve(1)
        pump(.25, False)
        check('disabled_before_first_enable', False)
        pump(.25, True)
        check('enabled_curve', True)
        pump(.25, False)
        check('explicit_disable_stops_output', False)
        pump(.25, True)
        check('old_curve_stays_disabled_after_reenable', False)
        send_curve(2)
        pump(.25, True)
        check('new_curve_after_reenable', True)
        pump(.5)
        check('missing_heartbeat_stops_output', False)
        pump(.2, True, .30)
        send_curve(3)
        pump(.25, True, .30)
        check('tracking_in_band', True, False, -.45)
        pump(.25, True, 1.2)
        check('clockwise_yaw_limit', True, True, -1.)
        pump(.25, True, -1.2)
        check('counterclockwise_yaw_limit', True, True, 1.)
        pump(.25, True, .36)
        check('enter_heading_hold', True, True)
        send_curve(4)
        pump(.25, True, .30)
        check('replan_preserves_heading_hold', True, True, -.45)
        pump(.25, True, .25)
        check('resume_translation', True, False)
        pump(.25, True, .36)
        check('enter_hold_again', True, True)
        pump(.25, False, .30)
        pump(.2, True, .30)
        send_curve(5)
        pump(.25, True, .30)
        check('disable_clears_heading_hold', True, False)
        pump(.25, True, .36)
        pump(.5, yaw=.30)
        check('heartbeat_expiry_stops_turn', False)
        pump(.2, True, .30)
        send_curve(6)
        pump(.25, True, .30)
        check('heartbeat_expiry_clears_heading_hold', True, False)
        assert process.poll() is None
        state = master.getSystemState('/controller_enable_observer')[2]
        nodes = sorted({node for group in state for topic, names in group for node in names})
        assert not any('guard' in node or 'go2_navigation_executor' in node or 'relay' in node for node in nodes)
        report = {'result': 'passed', 'cases': results, 'parsed_navigation_configs': configurations,
                  'nodes': nodes,
                  'scope': 'Synthetic odometry and spline on private master11337. Output confined to candidate_velocity; no SDK, driver or physical robot control.'}
        destination = project.parent / 'workspace/feedback/shadow-stop-fix'
        destination.mkdir(parents=True, exist_ok=True)
        (destination / 'controller-test.json').write_text(json.dumps(report, indent=2) + '\n')
        print(json.dumps(report, indent=2))
    finally:
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                process.terminate()
                process.wait(timeout=5)
        output.close()


if __name__ == '__main__':
    main()
