#!/usr/bin/env python3
# Copyright (c) 2026 STU FEI URK
# SPDX-License-Identifier: MIT
"""Reproducible simulation experiment; control never reads truth or MAVROS pose."""
import argparse
import datetime
import json
import hashlib
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import yaml

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from mavros_msgs.msg import PositionTarget, State
from mavros_msgs.srv import CommandBool, CommandTOL, SetMode
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class Experiment(Node):
    def __init__(self):
        super().__init__('localization_experiment', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.vehicle = State()
        self.wall_started = time.monotonic()
        self.events = []
        self.state_sub = self.create_subscription(State, '/mavros/state', self.state_cb, qos_profile_sensor_data)
        self.events_pub = self.create_publisher(String, '/experiment/events', 10)
        self.targets = self.create_publisher(PositionTarget, '/mavros/setpoint_raw/local', 10)
        self.mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.mission_stage, self.progress = '', {}
        durable = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mission_sub = self.create_subscription(String, '/mission_control/state', self.stage_cb, durable)
        self.progress_sub = self.create_subscription(String, '/mission_control/progress', self.progress_cb, durable)
        self.gps_switch = self.create_client(SetBool, '/localization/set_gps_enabled')
        self.vo_switch = self.create_client(SetBool, '/localization/set_vo_enabled')
        self.outlier_client = self.create_client(Trigger, '/localization/inject_gps_outlier')

    def stage_cb(self, msg):
        self.mission_stage = msg.data
        self.event('MISSION_'+msg.data)

    def progress_cb(self, msg):
        self.progress = json.loads(msg.data)
        self.event('GOAL', **{k: v for k, v in self.progress.items() if k != 'sim_time'})

    @property
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def state_cb(self, msg):
        self.vehicle = msg

    def event(self, phase, **data):
        entry = dict(sim_time=self.now, wall_elapsed_seconds=time.monotonic()-self.wall_started,
                     phase=phase, **data)
        self.events.append(entry)
        self.events_pub.publish(String(data=json.dumps(entry)))
        print(json.dumps(entry), flush=True)

    def wait(self, condition, timeout=180):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if condition():
                return
        raise TimeoutError('Experiment wait timed out')

    def call(self, client, request):
        self.wait(client.service_is_ready, 30)
        future = client.call_async(request)
        self.wait(future.done, 15)
        response = future.result()
        if not (getattr(response, 'success', None) or getattr(response, 'mode_sent', False)):
            raise RuntimeError(f'Service rejected: {client.srv_name}: {response}')
        return response

    def mode(self, name):
        self.call(self.mode_client, SetMode.Request(custom_mode=name))
        self.wait(lambda: self.vehicle.mode == name, 20)

    def velocity_for(self, seconds, velocity=(0.0, 0.0, 0.0)):
        start, deadline, last = self.now, time.monotonic()+max(60, seconds*12), -1e9
        while self.now-start < seconds:
            if time.monotonic() > deadline:
                raise TimeoutError('Simulation stalled during excitation')
            rclpy.spin_once(self, timeout_sec=0.02)
            if time.monotonic()-last < 0.04:
                continue
            last = time.monotonic()
            msg = PositionTarget()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'map'
            msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            msg.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ |
                             PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ |
                             PositionTarget.IGNORE_YAW)
            msg.velocity.x, msg.velocity.y, msg.velocity.z = velocity
            msg.yaw_rate = 0.0
            self.targets.publish(msg)

    def characterize(self, stationary_only=False):
        self.wait(lambda: self.vehicle.connected and self.now > 0)
        self.event('STATIONARY')
        self.wait(lambda: self.now >= (30 if stationary_only else 25))
        if stationary_only:
            self.event('DONE')
            return
        self.mode('GUIDED')
        self.call(self.arm_client, CommandBool.Request(value=True))
        self.wait(lambda: self.vehicle.armed, 20)
        self.event('TAKEOFF')
        req = CommandTOL.Request(altitude=2.0, yaw=float('nan'))
        self.call(self.takeoff_client, req)
        takeoff_start = self.now
        self.wait(lambda: self.now-takeoff_start >= 8)
        self.event('HOVER')
        self.velocity_for(6)
        for velocity in [(0.0, -0.35, 0.0), (0.35, 0.0, 0.0),
                         (0.0, 0.35, 0.0), (-0.35, 0.0, 0.0)]:
            self.event('MOVE', velocity_enu=velocity)
            self.velocity_for(5, velocity)
            self.event('HOVER')
            self.velocity_for(2)
        self.velocity_for(8)
        self.event('LAND')
        self.mode('LAND')
        self.wait(lambda: not self.vehicle.armed, 180)
        self.event('DONE')

    def fly_mission(self, faults, output):
        self.wait(lambda: self.vehicle.connected and self.now > 0)
        self.event('AUTONOMOUS_MISSION')
        deadline = time.monotonic()+600
        gps_off, gps_on, vo_off, vo_on, outlier = None, None, None, None, False
        graph_saved = False
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            if self.mission_stage == 'ABORT':
                raise RuntimeError('Controller aborted; inspect mission.log')
            if self.mission_stage == 'DONE':
                if self.vehicle.armed:
                    raise RuntimeError('DONE while still armed')
                if faults and not (gps_on is not None and vo_on is not None and outlier):
                    raise RuntimeError('Flight finished before all requested fault tests')
                self.event('DONE')
                return
            if not graph_saved and self.progress.get('waypoint') == 1:
                graph = {name: self.get_subscriber_names_and_types_by_node(name, '/')
                         for name in ['mission_control', 'localization_estimator']}
                (output/'subscriptions.json').write_text(json.dumps(graph, indent=2)+'\n')
                graph_saved = True
            if not faults:
                continue
            if (gps_off is None and self.progress.get('waypoint') == 2
                    and self.now-self.progress.get('sim_time', self.now) >= 1):
                self.call(self.gps_switch, SetBool.Request(data=False))
                gps_off = self.now
                self.event('GPS_OFF')
            if gps_off is not None and gps_on is None and self.now-gps_off >= 15:
                self.call(self.gps_switch, SetBool.Request(data=True))
                gps_on = self.now
                self.event('GPS_ON', duration_sim_seconds=gps_on-gps_off)
            if gps_on is not None and not outlier and self.now-gps_on >= 3:
                self.call(self.outlier_client, Trigger.Request())
                outlier = True
                self.event('GPS_OUTLIER')
            if gps_on is not None and vo_off is None and self.now-gps_on >= 8:
                self.call(self.vo_switch, SetBool.Request(data=False))
                vo_off = self.now
                self.event('VO_OFF')
            if vo_off is not None and vo_on is None and self.now-vo_off >= 3:
                self.call(self.vo_switch, SetBool.Request(data=True))
                vo_on = self.now
                self.event('VO_ON', duration_sim_seconds=vo_on-vo_off)
        raise TimeoutError('Mission did not finish in ten wall-clock minutes')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--stationary-only', action='store_true')
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--gui-engine', choices=['ogre', 'ogre2'], default='ogre2',
                        help='Display renderer only; the teacher sensor renderer is unchanged')
    parser.add_argument('--gpu-gui', action='store_true',
                        help='WSL compatibility: separate D3D12 GUI and software-rendered server')
    parser.add_argument('--mission', action='store_true', help='Own EKF and autonomous two-lap controller')
    parser.add_argument('--faults', action='store_true', help='Live teacher GPS/VO/outlier services during mission')
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    root = Path(__file__).resolve().parents[1]
    teacher = Path(os.environ.get('LRS_URK_DIR', str(Path.home()/'LRS-URK')))
    ardupilot = Path(os.environ.get('ARDUPILOT_DIR', str(Path.home()/'ardupilot')))
    scenario = 'mission-faults' if args.faults else 'mission' if args.mission else 'characterization'
    if args.faults and not args.mission:
        parser.error('--faults requires --mission')
    if args.gpu_gui and not args.gui:
        parser.error('--gpu-gui requires --gui')
    output = args.output or root/'runs'/f'{scenario}-s{args.seed}-{datetime.datetime.now():%Y%m%d-%H%M%S}'
    output.mkdir(parents=True, exist_ok=False)
    print(f'Run: {output}', flush=True)
    processes, handles = [], []
    wall_start = time.monotonic()
    experiment, passed = None, False
    manifest = dict(seed=args.seed, stationary_only=args.stationary_only, scenario=scenario,
                    source_commit=subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=root, text=True).strip(),
                    git_status=subprocess.check_output(['git', 'status', '--short'], cwd=root, text=True),
                    started=datetime.datetime.now().astimezone().isoformat())
    manifest['source_sha256'] = {
        str(path.relative_to(root)): hashlib.sha256(path.read_bytes()).hexdigest()
        for path in [root/'src/lrs_assignment1/src/mission_node.cpp',
                     root/'src/lrs_assignment1/include/lrs_assignment1/localization_takeoff.hpp',
                     root/'src/lrs_localization/lrs_localization/filter.py',
                     root/'src/lrs_localization/lrs_localization/estimator.py',
                     root/'src/lrs_localization/lrs_localization/protocol.py',
                     root/'src/lrs_localization/config/filter.yaml',
                     root/'src/lrs_localization/config/mission_gui.config', Path(__file__).resolve()]}
    manifest['filter_parameters'] = yaml.safe_load((root/'src/lrs_localization/config/filter.yaml').read_text())
    manifest['ros_distro'] = os.environ.get('ROS_DISTRO')
    manifest['rendering_environment'] = {name: os.environ.get(name) for name in
                                       ['GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE', 'LP_NUM_THREADS']}
    manifest['gui_engine'] = args.gui_engine if args.gui else None
    manifest['gpu_gui'] = args.gpu_gui
    manifest['external_revisions'] = {
        name: subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=path, text=True).strip()
        for name, path in [('teacher', teacher), ('ardupilot', ardupilot),
                           ('ardupilot_gazebo', Path(os.environ.get('ARDUPILOT_GAZEBO_DIR', str(Path.home()/'ardupilot_gazebo'))))]}

    def start(name, command, env=None):
        handle = (output/f'{name}.log').open('w')
        handles.append(handle)
        process = subprocess.Popen(command, cwd=output, stdout=handle, stderr=subprocess.STDOUT,
                                   stdin=subprocess.PIPE, start_new_session=True, env=env)
        processes.append((name, process))
        return process

    def stop(name, process):
        if process.poll() is None:
            if name in ['mission', 'sensors']:
                # ros2 launch forwards SIGINT; signaling its whole group twice
                # interrupts Python cleanup after an otherwise successful run.
                process.send_signal(signal.SIGINT)
            else:
                os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()
        if process.stdin:
            process.stdin.close()

    try:
        start('recorder', ['ros2', 'bag', 'record', '-a', '--use-sim-time', '-o', str(output/'bag')])
        start('sensors', ['ros2', 'launch', 'localization_sensor_sim', 'localization_sensors.launch.py', f'seed:={args.seed}'])
        start('monitor', ['ros2', 'run', 'lrs_localization', 'sensor_monitor', '--ros-args', '-p', 'use_sim_time:=true'])
        if args.mission:
            start('mission', ['ros2', 'launch', 'lrs_localization', 'mission.launch.py'])
        gz = ['gz', 'sim', '-r', '-v', '3', '--seed', str(args.seed)]
        if not args.gui or args.gpu_gui:
            gz.append('-s')
        else:
            gz += ['--gui-config', str(root/'src/lrs_localization/config/mission_gui.config'),
                   '--render-engine-gui', args.gui_engine]
        server_env = None
        if args.gpu_gui:
            server_env = os.environ.copy()
            server_env.update(LIBGL_ALWAYS_SOFTWARE='1', GALLIUM_DRIVER='llvmpipe')
            server_env.setdefault('LP_NUM_THREADS', '4')
        start('gazebo', gz+[str(teacher/'worlds/fei_lrs_gazebo_localization.world')], server_env)
        if args.gpu_gui:
            gui_env = os.environ.copy()
            gui_env.pop('LIBGL_ALWAYS_SOFTWARE', None)
            gui_env.pop('LP_NUM_THREADS', None)
            gui_env['GALLIUM_DRIVER'] = 'd3d12'
            manifest['gui_rendering_environment'] = {name: gui_env.get(name) for name in
                                                    ['GALLIUM_DRIVER', 'LIBGL_ALWAYS_SOFTWARE', 'LP_NUM_THREADS']}
            start('gazebo_gui', ['gz', 'sim', '-g', '-v', '3', '--gui-config',
                                str(root/'src/lrs_localization/config/mission_gui.config'),
                                '--render-engine-gui', args.gui_engine], gui_env)
        start('sitl', [str(ardupilot/'build/sitl/bin/arducopter'), '-S', '-I0', '--model', 'JSON', '--speedup', '1',
                       '--defaults', f'{ardupilot}/Tools/autotest/default_params/copter.parm,{ardupilot}/Tools/autotest/default_params/gazebo-iris.parm',
                       '--home', '48.15084570555732,17.072729745416016,150,0'])
        deadline = time.monotonic()+40
        while True:
            try:
                with socket.create_connection(('127.0.0.1', 5760), timeout=0.3):
                    break
            except OSError:
                if time.monotonic() > deadline:
                    raise TimeoutError('SITL TCP did not start')
                time.sleep(0.2)
        start('mavros', ['ros2', 'run', 'mavros', 'mavros_node', '--ros-args', '-p', 'fcu_url:=tcp://127.0.0.1:5760'])
        rclpy.init(args=[])
        experiment = Experiment()
        if args.mission:
            experiment.fly_mission(args.faults, output)
        else:
            experiment.characterize(args.stationary_only)
        until = experiment.now+1
        experiment.wait(lambda: experiment.now >= until)
        passed = True
    except Exception as exc:
        manifest['error'] = repr(exc)
        print(f'Experiment failed: {exc}', flush=True)
    finally:
        if experiment is not None:
            if experiment.vehicle.armed:
                try:
                    experiment.mode('LAND')
                    experiment.wait(lambda: not experiment.vehicle.armed, 90)
                except Exception as exc:
                    print(f'Cleanup landing: {exc}', flush=True)
            manifest['events'] = experiment.events
            manifest['final_armed'] = experiment.vehicle.armed
            manifest['last_sim_time'] = experiment.now
        for name, process in reversed(processes):
            stop(name, process)
        manifest['process_exit_codes'] = {name: process.returncode for name, process in processes}
        for handle in handles:
            handle.close()
        if experiment is not None:
            experiment.destroy_node()
            rclpy.shutdown()
        manifest['passed'] = passed
        manifest['ended'] = datetime.datetime.now().astimezone().isoformat()
        manifest['wall_duration_seconds'] = time.monotonic()-wall_start
        (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())
