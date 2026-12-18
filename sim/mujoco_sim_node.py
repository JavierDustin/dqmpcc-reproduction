#!/usr/bin/env python3
"""Real-time ROS 2 bridge between quad_sim.QuadSim and dq_mpcc's MujocoInterface.

  sub  /<quad>/trpy_cmd   quadrotor_msgs/TRPYCommand  (thrust [N], angular_velocity = w_cmd, body)
  pub  /<quad>/odom       nav_msgs/Odometry           (position, orientation, velocity in WORLD frame)
  pub  /<quad>/imu        sensor_msgs/Imu             (gyro and specific force, body frame)
  pub  /<quad>/collision  std_msgs/Bool               (True while the drone touches the floor or a gate)
  srv  /<quad>/sim/reset  std_srvs/Trigger            (drone back on the floor at the origin)

The controller times itself with the wall clock, so the physics must run in real time.
Everything runs in ONE thread: the time left before the next physics step is spent in
executor.spin_once(), so ROS callbacks never fight the physics loop for Python's GIL.
"""
import argparse
import signal
import time

import mujoco
import mujoco.viewer
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import TRPYCommand
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from quad_sim import QuadSim

# Odometry noise of the paper's SIL campaign (Section VI)
NOISE = dict(pos=0.01, att=np.deg2rad(0.5), vel=0.01, gyro=0.035)


def quat_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz,
                     aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx,
                     aw * bz + ax * by - ay * bx + az * bw])


def small_rot_quat(rv):
    a = np.linalg.norm(rv)
    if a < 1e-12:
        return np.array([1.0, 0, 0, 0])
    return np.concatenate([[np.cos(a / 2)], np.sin(a / 2) * rv / a])


class SimNode(Node):
    def __init__(self, sim, args):
        super().__init__('mujoco_quad_sim')
        self.sim, self.args = sim, args
        self.rng = np.random.default_rng(args.seed)
        self.last_cmd_time = 0.0
        base = '/' + args.quad
        self.pub_odom = self.create_publisher(Odometry, base + '/odom', 10)
        self.pub_imu = self.create_publisher(Imu, base + '/imu', 10)
        self.pub_col = self.create_publisher(Bool, base + '/collision', 10)
        self.create_subscription(TRPYCommand, base + '/trpy_cmd', self.on_cmd, 10)
        self.create_service(Trigger, base + '/sim/reset', self.on_reset)
        self.get_logger().info(
            f'MuJoCo quad sim on {base}: dt={sim.dt * 1e3:.1f} ms, publish {args.pub_rate:.0f} Hz, '
            f'solid_gates={args.solid_gates}, noise={args.noise}, seed={args.seed}')

    def on_cmd(self, msg):
        w = msg.angular_velocity
        self.sim.set_cmd(msg.thrust, (w.x, w.y, w.z))
        self.last_cmd_time = time.monotonic()

    def on_reset(self, req, res):
        self.sim.reset()
        res.success, res.message = True, 'reset to the origin'
        self.get_logger().info('reset')
        return res

    def step(self):
        """One physics step. Cut the motors if the controller went silent (watchdog)."""
        if time.monotonic() - self.last_cmd_time > self.args.cmd_timeout:
            self.sim.set_cmd(0.0, (0, 0, 0))
        self.sim.step()

    def publish(self):
        p, q, v = self.sim.pos(), self.sim.quat(), self.sim.vel()
        w, a = self.sim.omega(), self.sim.accel()
        touching = self.sim.contacts()
        if self.args.noise:
            r = self.rng.normal
            p = p + r(0, NOISE['pos'], 3)
            q = quat_mul(q, small_rot_quat(r(0, NOISE['att'], 3)))
            v = v + r(0, NOISE['vel'], 3)
            w = w + r(0, NOISE['gyro'], 3)
        stamp = self.get_clock().now().to_msg()

        od = Odometry()
        od.header.stamp, od.header.frame_id, od.child_frame_id = stamp, 'world', 'base_link'
        od.pose.pose.position.x, od.pose.pose.position.y, od.pose.pose.position.z = p
        o = od.pose.pose.orientation
        o.w, o.x, o.y, o.z = q
        od.twist.twist.linear.x, od.twist.twist.linear.y, od.twist.twist.linear.z = v   # WORLD frame
        od.twist.twist.angular.x, od.twist.twist.angular.y, od.twist.twist.angular.z = w
        self.pub_odom.publish(od)

        im = Imu()
        im.header.stamp, im.header.frame_id = stamp, 'base_link'
        im.orientation.w, im.orientation.x, im.orientation.y, im.orientation.z = q
        im.angular_velocity.x, im.angular_velocity.y, im.angular_velocity.z = w
        im.linear_acceleration.x, im.linear_acceleration.y, im.linear_acceleration.z = a
        self.pub_imu.publish(im)

        if touching:
            self.pub_col.publish(Bool(data=True))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ref', default='/ws/src/dq_mpcc/controller/path_planing/ref_flat_waypoints.json')
    ap.add_argument('--quad', default='quadrotor')
    ap.add_argument('--solid-gates', action='store_true', help='gates collide (default: pass-through, as in Table III)')
    ap.add_argument('--noise', action='store_true', help='odometry noise of the paper (Section VI)')
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--pub-rate', type=float, default=250.0, help='odom/imu rate [Hz]')
    ap.add_argument('--cmd-timeout', type=float, default=0.2, help='zero thrust after this silence [s]')
    ap.add_argument('--headless', action='store_true')
    args = ap.parse_args()

    sim = QuadSim(args.ref, solid_gates=args.solid_gates, show_path=not args.headless)
    # Ctrl-C, kill and docker stop all end the loop below through KeyboardInterrupt
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = SimNode(sim, args)
    ex = SingleThreadedExecutor()
    ex.add_node(node)

    viewer = None if args.headless else mujoco.viewer.launch_passive(sim.model, sim.data)
    pub_every = max(1, round(1.0 / (args.pub_rate * sim.dt)))
    t_next, k, t_view, late = time.perf_counter(), 0, 0.0, 0
    try:
        while rclpy.ok() and (viewer is None or viewer.is_running()):
            node.step()
            k += 1
            if k % pub_every == 0:
                node.publish()
            now = time.perf_counter()
            if viewer is not None and now - t_view > 1 / 60:
                viewer.sync()
                t_view = now
            # real-time pacing on the wall clock; the waiting time serves the ROS callbacks
            t_next += sim.dt
            while (slack := t_next - time.perf_counter()) > 0:
                ex.spin_once(timeout_sec=slack)
            if slack < -0.05:                # fell behind by > 50 ms: resync, do not try to catch up
                late += 1
                t_next = time.perf_counter()
                if late % 10 == 1:
                    node.get_logger().warn(f'sim behind real time ({late} resyncs)')
    except KeyboardInterrupt:
        pass
    finally:
        if viewer is not None:
            viewer.close()
        ex.shutdown()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()