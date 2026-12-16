"""Run independent Webots navigation trials and record the measured results."""

import argparse
import json
import math
from pathlib import Path
import os
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_msgs.msg import Bool


ROUTE = ((1.66, 1.55), (-1.66, 1.55), (-1.80, -1.72), (0.0, -1.89))
RADIUS = 0.40
TIME_LIMIT = 130.0
STATUS_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: "SUCCEEDED",
    GoalStatus.STATUS_CANCELED: "CANCELED",
    GoalStatus.STATUS_ABORTED: "ABORTED",
}


class Trial(Node):
    def __init__(self, number, context):
        super().__init__(f'practice06_experiment_{number}', context=context, parameter_overrides=[
            Parameter('use_sim_time', value=True),
        ])
        self.trial_executor = SingleThreadedExecutor(context=context)
        self.trial_executor.add_node(self)
        self.action = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.lifecycle = self.create_client(GetState, '/bt_navigator/get_state')
        self.create_subscription(PoseStamped, '/practice06/pose_gt', self.on_pose, 30)
        self.create_subscription(Bool, '/practice06/contact', self.on_contact, 30)
        self.started = None
        self.pose = None
        self.contact_ready = False
        self.in_contact = False
        self.samples = []
        self.collisions = []
        self.times = []
        self.status = 'STARTUP_ERROR'
        self.error = ''
        self.elapsed = None

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_pose(self, msg):
        position = msg.pose.position
        self.pose = (position.x, position.y)
        if self.started is None:
            return
        stamp = msg.header.stamp
        elapsed = stamp.sec + stamp.nanosec / 1e9 - self.started
        if elapsed < 0:
            return
        self.samples.append([elapsed, *self.pose])
        if len(self.times) < len(ROUTE) and math.dist(self.pose, ROUTE[len(self.times)]) <= RADIUS:
            self.times.append(elapsed)

    def on_contact(self, msg):
        self.contact_ready = True
        if msg.data and not self.in_contact and self.started is not None:
            self.collisions.append(max(0.0, self.now() - self.started))
        self.in_contact = msg.data

    def wait(self, predicate, process, seconds, sim_deadline=None):
        deadline = time.monotonic() + seconds
        while self.context.ok() and process.poll() is None and time.monotonic() < deadline:
            if predicate():
                return True
            if sim_deadline is not None and self.now() > sim_deadline:
                return False
            self.trial_executor.spin_once(timeout_sec=0.1)
        return False

    def run(self, process):
        ready = self.wait(
            lambda: self.pose is not None and self.contact_ready and self.now() > 0
            and self.action.server_is_ready() and self.lifecycle.service_is_ready(),
            process, 50.0,
        )
        if not ready:
            self.error = 'Нет ответа Nav2, часов или данных супервизора'
            return
        startup_deadline = time.monotonic() + 35.0
        while time.monotonic() < startup_deadline:
            request = self.lifecycle.call_async(GetState.Request())
            if not self.wait(request.done, process, 2.0):
                self.lifecycle.remove_pending_request(request)
                if process.poll() is not None:
                    break
                continue
            if request.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                break
        else:
            self.error = 'Навигатор не перешёл в состояние active'
            return
        if process.poll() is not None:
            self.error = 'Launch завершился при ожидании навигатора'
            return

        goal = NavigateThroughPoses.Goal()
        for x, y in ROUTE:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            goal.poses.append(pose)
        self.started = self.now()
        if self.in_contact:
            self.collisions.append(0.0)
        request = self.action.send_goal_async(goal)
        if not self.wait(request.done, process, 10.0):
            self.status = 'GOAL_TIMEOUT'
            return
        handle = request.result()
        if not handle.accepted:
            self.status = 'REJECTED'
            return
        result = handle.get_result_async()
        finished = self.wait(result.done, process, 175.0, self.started + TIME_LIMIT)
        self.elapsed = self.now() - self.started
        if not finished:
            self.status = 'LAUNCH_EXITED' if process.poll() is not None else 'TIMEOUT'
            if process.poll() is None:
                cancel = handle.cancel_goal_async()
                self.wait(cancel.done, process, 3.0)
            return
        response = result.result()
        self.status = STATUS_NAMES.get(response.status, str(response.status))
        self.error = str(response.result.error_code)
        if response.result.error_msg:
            self.error += ' ' + response.result.error_msg

    def report(self):
        final_distance = math.dist(self.pose, ROUTE[-1]) if self.pose is not None else None
        return {
            'status': self.status,
            'error': self.error,
            'route': ROUTE,
            'radius_m': RADIUS,
            'time_limit_s': TIME_LIMIT,
            'travel_time_s': self.elapsed,
            'arrival_times_s': self.times + [None] * (len(ROUTE) - len(self.times)),
            'final_distance_m': final_distance,
            'collisions_s': self.collisions,
            'successful': (
                self.status == 'SUCCEEDED' and len(self.times) == len(ROUTE)
                and final_distance is not None and final_distance <= RADIUS
                and not self.collisions and self.elapsed <= TIME_LIMIT
            ),
        }


def stop_launch(process):
    for sig, timeout in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 2)):
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            continue
        except ProcessLookupError:
            return


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, choices=(1, 5), default=5)
    parser.add_argument('--output', type=Path, default=Path('results'))
    parser.add_argument('--mode', choices=('realtime', 'fast'), default='realtime')
    parser.add_argument('--rviz', action='store_true')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if any((args.output / f'run_{i:02d}').exists() for i in range(1, args.runs + 1)):
        parser.error('Для новой серии выберите пустой каталог --output')
    base_domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    successful = 0
    try:
        for i in range(1, args.runs + 1):
            directory = args.output / f'run_{i:02d}'
            directory.mkdir()
            domain = (base_domain + os.getpid() + i) % 102
            context = Context()
            rclpy.init(context=context, domain_id=domain)
            trial = Trial(i, context)
            with (directory / 'launch.log').open('w') as log:
                process = subprocess.Popen(
                    ['ros2', 'launch', 'practice06', 'spawn_robot.launch.py',
                     f'mode:={args.mode}', f'use_rviz:={str(args.rviz).lower()}'],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                    env={**os.environ, 'ROS_DOMAIN_ID': str(domain),
                         'PRACTICE06_FAST_RATE': '2.5' if args.mode == 'fast' else '0'},
                )
                try:
                    trial.run(process)
                except KeyboardInterrupt:
                    trial.status = 'INTERRUPTED'
                    raise
                finally:
                    report = trial.report()
                    (directory / 'result.json').write_text(json.dumps(report, indent=2))
                    with (directory / 'trajectory.csv').open('w') as trajectory:
                        trajectory.write('time_s,x_m,y_m\n')
                        for row in trial.samples:
                            trajectory.write(','.join(f'{value:.6f}' for value in row) + '\n')
                    successful += int(report['successful'])
                    print(f'{directory.name}: {report["status"]}, '
                          f'точек {len(trial.times)}/{len(ROUTE)}, '
                          f'столкновений {len(trial.collisions)}, '
                          f'время {trial.elapsed}, код {trial.error}', flush=True)
                    stop_launch(process)
                    trial.trial_executor.shutdown()
                    trial.destroy_node()
                    context.try_shutdown()
    except KeyboardInterrupt:
        return 130
    return int(successful != args.runs)


if __name__ == '__main__':
    raise SystemExit(main())
