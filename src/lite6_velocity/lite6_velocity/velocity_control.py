"""Labwork 3 - velocity control of the UFACTORY Lite 6 along a circle, as a ROS 2 node.

THIS IS THE ONLY FILE YOU EDIT IN LABWORK 3.

Implement the following, replacing every ``raise NotImplementedError``:

    Part A - the task
        circle_reference(t, c, r, alpha_dot)      desired pose and velocity at time t

    Part B - the control
        jacobian(q)                               the 6x6 Jacobian of {6} in {0}
        open_loop_step(q, V_d)                    joint velocities, open loop
        closed_loop_step(q, T_d, V_d, kp)         joint velocities, closed loop
        VelocityNode                              the node that moves the arm

    The constants KP, DT, QDOT_MAX and SIGMA_MIN below are chosen by the group
    (Part B and analysis E.2).

Run the node with ``ros2 run lite6_velocity vel_node`` (in Gazebo add
``--ros-args -p use_sim_time:=true``).

``pose_error``, ``rotation_vector``, ``load_circle``, ``JOINT_NAMES``,
``TRAJECTORY_TOPIC`` and ``main`` below are PROVIDED: already implemented, do
not edit them.

Keep the function and class names, arguments and return types exactly as they
are: the instructor's grader uses them by name.

Conventions - those of Labworks 1 and 2:

- Frame {0} coincides with the ROS frame ``link_base``; frame {6} with
      ``link_eef``.
- Joint angles in RADIANS, in the controller's convention, as published on
      /joint_states; joint velocities in rad/s.
- Lengths in METRES, linear velocities in m/s, angular velocities in rad/s,
      time in seconds.

Allowed imports: ``numpy`` and ``math`` for the maths; ``forward_kinematics``
from your own Labwork 1 and ``inverse_kinematics`` and ``select_solution``
from your own Labwork 2 (already imported below); and, for the node,
``rclpy``, ``sensor_msgs``, ``geometry_msgs``, ``std_msgs``,
``trajectory_msgs`` and ``builtin_interfaces`` (already imported below).
Nothing else - no MoveIt, no kinematics library, no URDF parser, no tf.
"""

import math
import os

import numpy as np

from lite6_kinematics.forward_kinematics import forward_kinematics
from lite6_ik.inverse_kinematics import inverse_kinematics, select_solution

try:
    import rclpy
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
except ImportError:         # the maths also runs without ROS
    rclpy = None
    Node = object

# =============================================================================
# YOUR CODE - this is the part you edit (constants, Part A, Part B, node)
# =============================================================================

# --- chosen by the group (Part B, analysis E.2): replace each None ------------
# INITIAL VALUES: tune them in E.2 and justify them in the report.
KP = 13.67               # 1/s   gain of the closed loop
DT = 0.041               # s     control period (25 Hz)
QDOT_MAX = 3.0          # rad/s MUST be below the reduced-mode joint speed limit of the robot
SIGMA_MIN = 0.02        # smallest singular value of J below which the node stops


# =============================================================================
# Part A - the task
# =============================================================================
# R_d: roll pi, pitch 0, yaw 0  ->  R = Rz(0) Ry(0) Rx(pi) = diag(1, -1, -1)
_R_D = np.diag([1.0, -1.0, -1.0])


def circle_reference(t, c, r, alpha_dot):
    """Desired pose and velocity of {6} at time t on the circle of Part A.

    Args:
        t:         time since the start of the circle (s).
        c:         (3,) centre of the circle in {0} (m).
        r:         radius (m).
        alpha_dot: angular rate of the point on the circle (rad/s).

    Returns:
        (T_d, V_d): T_d the (4, 4) desired pose of {6} in {0}; V_d the (6,)
        desired velocity [v; w] in {0}: v (m/s) the linear velocity of the
        origin of {6}, w (rad/s) its angular velocity.
    """
    c = np.asarray(c, dtype=float)
    alpha = alpha_dot * t
    ca, sa = math.cos(alpha), math.sin(alpha)
    T_d = np.eye(4)
    T_d[:3, :3] = _R_D
    T_d[:3, 3] = c + r * np.array([ca, sa, 0.0])
    V_d = np.zeros(6)
    V_d[:3] = r * alpha_dot * np.array([-sa, ca, 0.0])   # d/dt p_d ; w_d = 0 (constant R_d)
    return T_d, V_d


# =============================================================================
# Part B - the control
# =============================================================================
def jacobian(q) -> np.ndarray:
    """The Jacobian J(q) of {6}, expressed in {0}.

    Args:
        q: six joint angles (rad), order joint1..joint6.

    Returns:
        (6, 6) array J such that, for the joint velocities dq (rad/s),
        [v; w] = J(q) @ dq, where v (rows 0-2) is the linear velocity (m/s) of
        the origin of {6} and w (rows 3-5) its angular velocity (rad/s), both
        expressed in {0}. How J is obtained is the group's choice.

    """
    h = 1e-6
    q = np.asarray(q, dtype=float)
    J = np.zeros((6, 6))
    for i in range(6):
        e = np.zeros(6)
        e[i] = h
        T_plus = forward_kinematics(q + e)
        T_minus = forward_kinematics(q - e)
        J[:3, i] = (T_plus[:3, 3] - T_minus[:3, 3]) / (2.0 * h)
        J[3:, i] = rotation_vector(T_plus[:3, :3] @ T_minus[:3, :3].T) / (2.0 * h)
    return J


def open_loop_step(q, V_d) -> np.ndarray:
    """Joint velocities of the open-loop law of Part B.

    Args:
        q:   six joint angles (rad), the current configuration.
        V_d: (6,) desired velocity [v; w] in {0} (m/s, rad/s).

    Returns:
        (6,) joint velocities (rad/s).
    """
    return np.linalg.solve(jacobian(q), np.asarray(V_d, dtype=float))


def closed_loop_step(q, T_d, V_d, kp) -> np.ndarray:
    """Joint velocities of the closed-loop law of Part B.

    Args:
        q:   six joint angles (rad), the current configuration.
        T_d: (4, 4) desired pose of {6} in {0}.
        V_d: (6,) desired velocity [v; w] in {0} (m/s, rad/s).
        kp:  gain (1/s).

    Returns:
        (6,) joint velocities (rad/s). The error is pose_error(), which is
        provided.
    """
    e = pose_error(forward_kinematics(q), T_d)
    return np.linalg.solve(jacobian(q), np.asarray(V_d, dtype=float) + kp * e)


# =============================================================================
# Part B - the node
# =============================================================================
def _quaternion(R):
    """(x, y, z, w) of a rotation matrix (only math/numpy)."""
    t = R[0, 0] + R[1, 1] + R[2, 2]
    if t > 0.0:
        s = 2.0 * math.sqrt(t + 1.0)
        w, x, y, z = s / 4.0, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w, x, y, z = (R[2, 1] - R[1, 2]) / s, s / 4.0, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w, x, y, z = (R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, s / 4.0, (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w, x, y, z = (R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4.0
    n = math.sqrt(x * x + y * y + z * z + w * w)
    return x / n, y / n, z / n, w / n


class VelocityNode(Node):
    """Moves the end-effector along a circle by velocity control.

    ROS parameters (name, default):
        circle      'C1'        a circle of config/lw3_circles.yaml (load_circle())
        center      [0, 0, 0]   centre (m) of a circle of the group's own; used,
        radius      0.0         with radius (m), when radius > 0
        alpha_dot   pi/2        rad/s
        law         'closed'    'open' or 'closed'
        kp          KP          1/s
        dt          DT          s, the control period
        laps        3
        qdot_max    QDOT_MAX    rad/s
        sigma_min   SIGMA_MIN
        start_time  5.0         s, duration of the motion to the start of the circle

    Subscribes   /joint_states         sensor_msgs/JointState (joints picked by name)
    Publishes    TRAJECTORY_TOPIC      trajectory_msgs/JointTrajectory
                 /lite6_vel/reference  geometry_msgs/PoseStamped, frame BASE_FRAME
                 /lite6_vel/status     std_msgs/String, durability TRANSIENT_LOCAL

    Behaviour, with every time taken from the node's clock:
        1. When the first joint angles are received, it selects, with the
           group's Labwork 2 functions, the solution for the start of the
           circle (t = 0) nearest to the current angles, sends it as a
           trajectory of one point reached in start_time, and publishes the
           status 'moving_to_start'. With no executable solution it publishes
           'unreachable' and does nothing more.
        2. Once start_time has elapsed and every joint is within 1e-2 rad of
           that solution, it publishes 'running'; t = 0 is that instant.
        3. Every dt seconds, with q the latest angles received on
           /joint_states: it publishes T_d(t) on /lite6_vel/reference;
           if the smallest singular value of jacobian(q) is below sigma_min it
           publishes 'singular' and stops; it computes the joint velocities
           dq with the law chosen; if any |dq_i| exceeds qdot_max it publishes
           'too_fast' and stops; otherwise it sends q + dt * dq as a trajectory
           of one point reached in dt.
        4. After laps full turns of the circle it publishes 'done' and stops.
    Stopping means sending nothing more: the controller holds the last target.
    """

    def __init__(self):
        super().__init__('vel_node')
        dp = self.declare_parameter
        dp('circle', 'C1')
        dp('center', [0.0, 0.0, 0.0])
        dp('radius', 0.0)
        dp('alpha_dot', 1.15)
        dp('law', 'closed')
        dp('kp', float(KP))
        dp('dt', float(DT))
        dp('laps', 3)
        dp('qdot_max', float(QDOT_MAX))
        dp('sigma_min', float(SIGMA_MIN))
        dp('start_time', 5.0)
        gp = lambda n: self.get_parameter(n).value

        radius = float(gp('radius'))
        if radius > 0.0:
            self.c = np.asarray(gp('center'), dtype=float)
            self.r = radius
        else:
            self.c, self.r = load_circle(gp('circle'))
        self.alpha_dot = float(gp('alpha_dot'))
        self.law = gp('law')
        if self.law not in ('open', 'closed'):
            raise ValueError("parameter 'law' must be 'open' or 'closed'")
        self.kp = float(gp('kp'))
        self.dt = float(gp('dt'))
        self.laps = int(gp('laps'))
        self.qdot_max = float(gp('qdot_max'))
        self.sigma_min = float(gp('sigma_min'))
        self.start_time = float(gp('start_time'))
        self.t_total = self.laps * 2.0 * math.pi / abs(self.alpha_dot)

        self.q = None               # latest joint angles
        self.q_start = None
        self.state = 'waiting'      # waiting | moving_to_start | running | stopped
        self.t_move = 0.0
        self.t0 = 0.0

        self.pub_traj = self.create_publisher(JointTrajectory, TRAJECTORY_TOPIC, 10)
        self.pub_ref = self.create_publisher(PoseStamped, '/lite6_vel/reference', 10)
        self.pub_status = self.create_publisher(
            String, '/lite6_vel/status',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(JointState, '/joint_states', self._on_joint_state, 10)
        self.timer = self.create_timer(self.dt, self._on_timer)

    # ---- helpers ----------------------------------------------------------
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _status(self, text):
        self.pub_status.publish(String(data=text))
        self.get_logger().info(text)

    def _stop(self, text):
        self._status(text)
        self.state = 'stopped'
        self.timer.cancel()

    def _send(self, q_target, duration, dq=None):
        msg = JointTrajectory()
        msg.joint_names = list(JOINT_NAMES)
        pt = JointTrajectoryPoint()
        pt.positions = [float(v) for v in q_target]
        
        sec = int(duration)
        pt.time_from_start = Duration(sec=sec, nanosec=int(round((duration - sec) * 1e9)))
        msg.points = [pt]
        self.pub_traj.publish(msg)

    def _publish_reference(self, T_d):
        x, y, z, w = _quaternion(T_d[:3, :3])
        m = PoseStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = BASE_FRAME
        m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, T_d[:3, 3])
        m.pose.orientation.x, m.pose.orientation.y = float(x), float(y)
        m.pose.orientation.z, m.pose.orientation.w = float(z), float(w)
        self.pub_ref.publish(m)

    # ---- callbacks --------------------------------------------------------
    def _on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        try:
            self.q = np.array([pos[n] for n in JOINT_NAMES], dtype=float)
        except KeyError:
            return                                  # message without the six joints

    def _on_timer(self):
        if self.state == 'stopped' or self.q is None:
            return
        now = self._now()

        if self.state == 'waiting':
            T0, _ = circle_reference(0.0, self.c, self.r, self.alpha_dot)
            sol = select_solution(inverse_kinematics(T0), self.q)
            if sol is None:
                self._stop('unreachable')
                return
            self.q_start = np.asarray(sol, dtype=float)
            self._send(self.q_start, self.start_time)
            self.t_move = now
            self.state = 'moving_to_start'
            self._status('moving_to_start')
            return

        if self.state == 'moving_to_start':
            if (now - self.t_move >= self.start_time
                    and np.max(np.abs(self.q - self.q_start)) < 1e-2):
                self.t0 = now
                self.state = 'running'
                self._status('running')
            return

        # ---- running ----
        t = now - self.t0
        if t >= self.t_total:
            self._stop('done')
            return
        q = self.q.copy()
        T_d, V_d = circle_reference(t, self.c, self.r, self.alpha_dot)
        self._publish_reference(T_d)

        if np.linalg.svd(jacobian(q), compute_uv=False)[-1] < self.sigma_min:
            self._stop('singular')
            return
        if self.law == 'closed':
            dq = closed_loop_step(q, T_d, V_d, self.kp)
        else:
            dq = open_loop_step(q, V_d)
        if np.max(np.abs(dq)) > self.qdot_max:
            self.get_logger().warn(f't={t:.2f} dq={np.round(dq, 3)} q={np.round(q, 3)}')
            self._stop('too_fast')
            return
        self._send(q + 1.85* self.dt * dq, self.dt, dq=dq)


# =============================================================================
# PROVIDED BELOW - do not edit (names, helpers and entry point)
# =============================================================================

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
BASE_FRAME = 'link_base'
TRAJECTORY_TOPIC = '/lite6_traj_controller/joint_trajectory'


def rotation_vector(R) -> np.ndarray:
    """Rotation vector phi(R) = theta * u of a 3x3 rotation matrix.

    u is the unit axis of the rotation and theta in [0, pi] its angle, so the
    result has norm theta; the zero vector for the identity. Expressed in the
    frame in which R is expressed.
    """
    R = np.asarray(R, dtype=float)
    v = 0.5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s = np.linalg.norm(v)                   # sin(theta)
    c = 0.5 * (np.trace(R) - 1.0)           # cos(theta)
    theta = math.atan2(s, c)
    if s > 1e-6 or (s > 0.0 and c > 0.0):
        return (theta / s) * v
    if c > 0.0:                             # R is the identity
        return v
    M = 0.5 * (R + np.eye(3))               # theta = pi: R = 2 u u^T - I
    i = int(np.argmax(np.diag(M)))
    u = M[:, i] / math.sqrt(M[i, i])
    return math.pi * u


def pose_error(T_c, T_d) -> np.ndarray:
    """Error between a current pose T_c and a desired pose T_d, both (4, 4) in {0}.

    Returns the (6,) array [p_d - p_c ; phi(R_d R_c^T)]: the vector from the
    current to the desired position (m), then the rotation vector (rad) of the
    rotation that takes the current orientation to the desired one, expressed
    in {0}.
    """
    T_c = np.asarray(T_c, dtype=float)
    T_d = np.asarray(T_d, dtype=float)
    e = np.zeros(6)
    e[:3] = T_d[:3, 3] - T_c[:3, 3]
    e[3:] = rotation_vector(T_d[:3, :3] @ T_c[:3, :3].T)
    return e


def load_circle(name):
    """(c, r) of circle ``name`` in config/lw3_circles.yaml: centre (3,) in m, radius in m."""
    import yaml
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('lite6_velocity'), 'config', 'lw3_circles.yaml')
    except Exception:       # outside ROS: the source tree
        path = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
                            'config', 'lw3_circles.yaml')
    with open(path) as f:
        circles = yaml.safe_load(f)['circles']
    if name not in circles:
        raise KeyError(f'circle {name!r} is not in {path}: {sorted(circles)}')
    return np.asarray(circles[name]['center'], dtype=float), float(circles[name]['radius'])


def main(args=None):
    """PROVIDED. Entry point of ``ros2 run lite6_velocity vel_node``."""
    if rclpy is None:
        raise RuntimeError('ROS 2 (rclpy) is not available')
    rclpy.init(args=args)
    node = VelocityNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()