#!/usr/bin/env python3
"""LW3 - Parte C: gravador de execucoes (ferramenta do grupo, FORA do pacote lite6_velocity).

Grava os registos BRUTOS de uma execucao do vel_node em 4 ficheiros CSV:
    <dir>/<nome>_pose.csv    t, x, y, z, qx, qy, qz, qw     pose medida de {6} em {0}
    <dir>/<nome>_joints.csv  t, q1..q6, v1..v6               /joint_states (v = NaN se nao existir)
    <dir>/<nome>_ref.csv     t, x, y, z                      /lite6_vel/reference (pose desejada publicada)
    <dir>/<nome>_status.csv  t, status                       /lite6_vel/status
    <dir>/<nome>_meta.json   fonte, argumentos

Pose medida:
    --source tf     Gazebo: tf link_base -> link_eef
    --source robot  Robo: /ufactory/robot_states (xarm_msgs/RobotMsg, campo pose = [x y z roll pitch yaw])

Uso (ordem): 1) arrancar este gravador  2) arrancar o vel_node  3) o gravador pára sozinho quando
o vel_node termina (done/singular/too_fast/unreachable). Ctrl+C tambem grava.

    # Gazebo
    python3 lw3_recorder.py C1_closed_3laps --source tf --ros-args -p use_sim_time:=true
    # Robo (sem use_sim_time)
    python3 lw3_recorder.py C1_closed_3laps_robot --source robot --pose-units-mm
"""
import argparse
import csv
import json
import math
import os
import sys

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import JointState
from std_msgs.msg import String

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
TERMINAL = {'done', 'singular', 'too_fast', 'unreachable'}

# Offset da garra (Gripper) configurado no controlador dos robos Lite 6: Z = 83.6 mm
TCP_OFFSET = (0.0, 0.0, 0.0836)


def _rot_matrix(roll, pitch, yaw):
    """Matriz de rotacao R = Rz(yaw) Ry(pitch) Rx(roll)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return (
        (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
        (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
        (-sp,     cp * sr,                cp * cr),
    )


def rpy_to_quat(roll, pitch, yaw):
    """Quaternião (x,y,z,w) de R = Rz(yaw) Ry(pitch) Rx(roll) (X-Y-Z fixos, como o LW1)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


class Recorder(Node):
    def __init__(self, a):
        super().__init__('lw3_recorder')
        self.a = a
        self.pose, self.joints, self.ref, self.status = [], [], [], []
        self.armed = False          # so aceita estados terminais depois de ver 'moving_to_start'
        self.finished = False
        self._stop_timer = None
        self._last_tf_stamp = None

        self.create_subscription(JointState, '/joint_states', self.on_joints, 50)
        self.create_subscription(PoseStamped, '/lite6_vel/reference', self.on_ref, 50)
        self.create_subscription(String, '/lite6_vel/status', self.on_status,
                                 QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if a.source == 'tf':
            from tf2_ros import Buffer, TransformListener
            self.buf = Buffer()
            self.listener = TransformListener(self.buf, self)
            self.create_timer(1.0 / a.rate, self.poll_tf)
        else:
            from rosidl_runtime_py.utilities import get_message
            msg_type = get_message('xarm_msgs/msg/RobotMsg')
            self.create_subscription(msg_type, '/ufactory/robot_states', self.on_robot, 50)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    # ---- pose ----
    def poll_tf(self):
        try:
            tf = self.buf.lookup_transform('link_base', 'link_eef', rclpy.time.Time())
        except Exception as e:
            self.get_logger().warn(f'TF erro: {e}', throttle_duration_sec=2.0)
            return
        t = self.now()
        if t <= 0.0 or t == self._last_tf_stamp:
            return
        self._last_tf_stamp = t
        p, q = tf.transform.translation, tf.transform.rotation
        self.pose.append((t, p.x, p.y, p.z, q.x, q.y, q.z, q.w))

    def on_robot(self, msg):
        x, y, z, roll, pitch, yaw = [float(v) for v in msg.pose[:6]]
        k = 1e-3 if self.a.pose_units_mm else 1.0
        x, y, z = x * k, y * k, z * k

        # Desconta o offset da garra (83.6 mm) para obter a pose real da flange {6} (link_eef)
        R = _rot_matrix(roll, pitch, yaw)
        dx, dy, dz = TCP_OFFSET
        x -= R[0][0] * dx + R[0][1] * dy + R[0][2] * dz
        y -= R[1][0] * dx + R[1][1] * dy + R[1][2] * dz
        z -= R[2][0] * dx + R[2][1] * dy + R[2][2] * dz

        self.pose.append((self.now(), x, y, z, *rpy_to_quat(roll, pitch, yaw)))

    # ---- restantes topicos ----
    def on_joints(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if not all(n in pos for n in JOINT_NAMES):
            return
        vel = dict(zip(msg.name, msg.velocity)) if len(msg.velocity) == len(msg.name) else {}
        s = msg.header.stamp
        t = s.sec + s.nanosec * 1e-9 if (s.sec or s.nanosec) else self.now()
        self.joints.append((t, *[pos[n] for n in JOINT_NAMES],
                            *[vel.get(n, float('nan')) for n in JOINT_NAMES]))

    def on_ref(self, msg):
        s = msg.header.stamp
        p = msg.pose.position
        self.ref.append((s.sec + s.nanosec * 1e-9, p.x, p.y, p.z))

    def on_status(self, msg):
        self.status.append((self.now(), msg.data))
        self.get_logger().info(f'status: {msg.data}')
        if msg.data == 'moving_to_start':
            self.armed = True
        if self.a.auto_stop and self.armed and msg.data in TERMINAL and self._stop_timer is None:
            self._stop_timer = self.create_timer(1.0, self._finish)   # deixa gravar mais 1 s

    def _finish(self):
        self.finished = True

    # ---- gravar ----
    def save(self):
        os.makedirs(self.a.dir, exist_ok=True)
        base = os.path.join(self.a.dir, self.a.name)

        def dump(suffix, header, rows):
            with open(f'{base}_{suffix}.csv', 'w', newline='') as f:
                w = csv.writer(f)
                w.writerow(header)
                w.writerows(rows)

        dump('pose', ['t', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'], self.pose)
        dump('joints', ['t'] + [f'q{i}' for i in range(1, 7)] + [f'v{i}' for i in range(1, 7)], self.joints)
        dump('ref', ['t', 'x', 'y', 'z'], self.ref)
        dump('status', ['t', 'status'], self.status)
        with open(f'{base}_meta.json', 'w') as f:
            json.dump({'source': self.a.source, 'argv': sys.argv, 'pose_units_mm': self.a.pose_units_mm}, f, indent=2)
        self.get_logger().info(
            f'gravado em {base}_*.csv  (pose={len(self.pose)}, joints={len(self.joints)}, '
            f'ref={len(self.ref)}, status={len(self.status)})')


def main():
    rclpy.init(args=sys.argv)
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('name', help='nome da execucao, ex.: C1_closed_3laps')
    p.add_argument('--source', choices=['tf', 'robot'], default='tf')
    p.add_argument('--dir', default='runs')
    p.add_argument('--rate', type=float, default=100.0, help='Hz de leitura do tf')
    p.add_argument('--no-auto-stop', dest='auto_stop', action='store_false')
    p.add_argument('--pose-units-mm', action='store_true',
                   help='robot: pose em mm (xarm_msgs/RobotMsg). Confirmar com ros2 topic echo')
    a = p.parse_args(remove_ros_args(sys.argv)[1:])
    node = Recorder(a)
    node.get_logger().info('a gravar... arranca agora o vel_node')
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.save()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()