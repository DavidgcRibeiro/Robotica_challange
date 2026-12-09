"""Labwork 2 - algebraic inverse kinematics of the UFACTORY Lite 6, as a ROS 2 node.

THIS IS THE ONLY FILE YOU EDIT IN LABWORK 2.

Implement the following, replacing every ``raise NotImplementedError``:

    Part B - the maths (no ROS needed)
        inverse_kinematics(T_d)                    every distinct solution for a pose
        select_solution(solutions, q_current)      the solution that is executed

    Part B - the node
        IkNode                                     reads a desired pose, publishes
                                                   the selected joint angles

Run the node with ``ros2 run lite6_ik ik_node``.

``transform_from_pose``, ``JOINT_LIMITS``, the constants ``TOL_SAME`` and
``TOL_WRIST`` and ``main`` below are PROVIDED: already implemented, do not edit
them.

Keep the function and class names, arguments and return types exactly as they
are: the checker node (``ik_check``), the study program (``ik_study``), the
tests in ``test/`` and the instructor's grader all use them by name.

Conventions - those of Labwork 1:

    * Frame {0} coincides with the ROS frame ``link_base``; frame {6} with
      ``link_eef``. The desired pose T_d is the pose of {6} in {0}.
    * Joint angles in RADIANS, in the controller's convention, as published on
      /joint_states (q = 0 is the controller's zero configuration).
    * Lengths in METRES.

Allowed imports: ``numpy`` and ``math`` for the maths, ``forward_kinematics``
from your own ``lite6_kinematics.forward_kinematics`` (already imported below),
and ``rclpy``, ``sensor_msgs`` and ``geometry_msgs`` for the node (already
imported below). Nothing else - no MoveIt, no kinematics library, no URDF
parser, no tf. ``test/test_inverse_kinematics.py`` checks the imports.
"""

import math

import numpy as np

from lite6_kinematics.forward_kinematics import forward_kinematics

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
except ImportError:         # the maths and its unit tests also run without ROS
    rclpy = None
    Node = object

JOINT_NAMES = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6']
BASE_FRAME = 'link_base'


# =============================================================================
# Part B - the maths
# =============================================================================
L1 = 0.2433
L2 = 0.2000
L3 = 0.0870
L4 = 0.2276
L5 = 0.0615


def _wrap_to_pi(angle: float) -> float:
    """Envolve um ângulo para o intervalo (-pi, pi]."""
    wrapped = (angle + math.pi) % (2.0 * math.pi) - math.pi
    if wrapped <= -math.pi:
        wrapped += 2.0 * math.pi
    return wrapped


def _angle_diff(a: float, b: float) -> float:
    """Menor diferença angular módulo 2*pi."""
    return abs(_wrap_to_pi(a - b))


def _rot_03(q1: float, q2: float, q3: float) -> np.ndarray:
    """Obtém a matriz de rotação R_03 a partir do forward_kinematics do Labwork 1."""
    frames = forward_kinematics([q1, q2, q3, 0.0, 0.0, 0.0], all_frames=True)
    return frames[3][:3, :3]


def inverse_kinematics(T_d) -> list:
    """Devolve todas as soluções distintas para T_d segundo as convenções da Parte A."""
    T_d = np.asarray(T_d, dtype=float)
    R06 = T_d[:3, :3]
    o6 = T_d[:3, 3]

    # 1. Posição do centro do punho
    p = o6 - L5 * R06[:, 2]
    px, py, pz = float(p[0]), float(p[1]), float(p[2])

    # 2. Candidatos para q1
    if math.hypot(px, py) < 1e-9:
        q1_candidates = [0.0]
    else:
        q1_base = math.atan2(py, px)
        q1_candidates = [_wrap_to_pi(q1_base), _wrap_to_pi(q1_base + math.pi)]

    raw_solutions = []

    for q1 in q1_candidates:
        c1, s1 = math.cos(q1), math.sin(q1)
        P1 = c1 * px + s1 * py
        P2 = pz - L1

        # 3. Critério de alcance e candidatos para q3
        K = (P1 * P1 + P2 * P2 - L2 * L2 - L3 * L3 - L4 * L4) / (2.0 * L2)
        disc = L3 * L3 + L4 * L4 - K * K

        # Tolerância para poses na fronteira do alcance (braço esticado/dobrado)
        if disc < -1e-7:
            continue
        disc = max(0.0, disc)
        sqrt_disc = math.sqrt(disc)

        atan_l = math.atan2(L4, L3)
        q3_candidates = [
            _wrap_to_pi(atan_l + math.atan2(K, sqrt_disc)),
            _wrap_to_pi(atan_l + math.atan2(K, -sqrt_disc)),
        ]

        for q3 in q3_candidates:
            # 4. Cálculo de q2
            s3, c3 = math.sin(q3), math.cos(q3)
            A = L2 + L3 * s3 - L4 * c3
            B = L3 * c3 + L4 * s3
            q2 = _wrap_to_pi(math.atan2(P1, P2) - math.atan2(B, A))

            # 5. Cálculo do punho esférico a partir de R_36 = R_03^T R_06
            R03 = _rot_03(q1, q2, q3)
            R36 = R03.T @ R06

            m11, m13 = R36[0, 0], R36[0, 2]
            m21, m22, m23 = R36[1, 0], R36[1, 1], R36[1, 2]
            m31, m33 = R36[2, 0], R36[2, 2]

            # Ângulo entre os eixos das juntas 4 e 6 (sin(theta5) = hypot(m13, m33), cos(theta5) = -m23)
            s5_mag = math.hypot(m13, m33)
            c5_val = -m23
            wrist_angle = math.atan2(s5_mag, c5_val)

            # Convenção: se ângulo < TOL_WRIST ou > pi - TOL_WRIST, eixos alinhados -> q4 = 0
            if wrist_angle < TOL_WRIST or wrist_angle > (math.pi - TOL_WRIST):
                q4 = 0.0
                if c5_val >= 0.0:  # q5 ~ 0
                    q5 = 0.0
                    q6 = _wrap_to_pi(math.atan2(m31, m11))
                else:              # q5 ~ pi
                    q5 = math.pi
                    q6 = _wrap_to_pi(math.atan2(m31, -m11)) # tinha q6 = -m31,-m11
                raw_solutions.append(np.array([q1, q2, q3, q4, q5, q6], dtype=float))
            else:
                # Ramo s5 > 0
                q5_pos = _wrap_to_pi(math.atan2(s5_mag, c5_val))
                q4_pos = _wrap_to_pi(math.atan2(-m33, -m13))
                q6_pos = _wrap_to_pi(math.atan2(m22, -m21))
                raw_solutions.append(np.array([q1, q2, q3, q4_pos, q5_pos, q6_pos], dtype=float))

                # Ramo s5 < 0
                q5_neg = _wrap_to_pi(math.atan2(-s5_mag, c5_val))
                q4_neg = _wrap_to_pi(math.atan2(m33, m13))
                q6_neg = _wrap_to_pi(math.atan2(-m22, m21))
                raw_solutions.append(np.array([q1, q2, q3, q4_neg, q5_neg, q6_neg], dtype=float))

    # 6. Remoção de duplicados (diferença máxima < TOL_SAME módulo 2*pi)
    unique_solutions = []
    for sol in raw_solutions:
        if not any(all(_angle_diff(sol[i], ex[i]) < TOL_SAME for i in range(6)) for ex in unique_solutions):
            unique_solutions.append(sol)

    return unique_solutions


def select_solution(solutions, q_current):
    """Seleciona a solução executável mais próxima de q_current."""
    if not solutions:
        return None
    q_current = np.asarray(q_current, dtype=float)
    two_pi = 2.0 * math.pi

    best_sol = None
    best_dist = float('inf')

    for sol in solutions:
        adjusted = np.zeros(6, dtype=float)
        possible = True

        for i in range(6):
            lo, hi = JOINT_LIMITS[i]
            best_qi = None
            best_diff = float('inf')

            # Calcula o k central mais próximo de q_current[i] e testa vizinhos
            k_center = round((q_current[i] - float(sol[i])) / two_pi)
            for k in (k_center - 1, k_center, k_center + 1):
                cand = float(sol[i]) + two_pi * k
                if lo <= cand <= hi:
                    diff = abs(cand - q_current[i])
                    if diff < best_diff:
                        best_diff = diff
                        best_qi = cand

            if best_qi is None:
                possible = False
                break
            adjusted[i] = best_qi

        if possible:
            dist = float(np.linalg.norm(adjusted - q_current))
            if dist < best_dist:
                best_dist = dist
                best_sol = adjusted

    return best_sol


class IkNode(Node):
    """Nó ROS 2 para a cinemática inversa algébrica do Lite 6."""

    def __init__(self, target_topic='/lite6_ik/target', joint_states_topic='/joint_states',
                 solution_topic='/lite6_ik/solution'):
        super().__init__('ik_node')
        self.q_latest = None
        self.pub = self.create_publisher(JointState, solution_topic, 10)
        self.sub_js = self.create_subscription(
            JointState, joint_states_topic, self.on_joint_state, 10)
        self.sub_target = self.create_subscription(
            PoseStamped, target_topic, self.on_target, 10)

    def on_joint_state(self, msg):
        pos = dict(zip(msg.name, msg.position))
        try:
            self.q_latest = np.array([pos[n] for n in JOINT_NAMES], dtype=float)
        except KeyError:
            return

    def on_target(self, msg):
        if self.q_latest is None:
            self.get_logger().warning('No joint states received yet; ignoring target.')
            return

        T_d = transform_from_pose(msg)
        solutions = inverse_kinematics(T_d)

        if not solutions:
            self.get_logger().info('unreachable')
            return

        q_selected = select_solution(solutions, self.q_latest)
        if q_selected is None:
            self.get_logger().info('out_of_range')
            return

        out = JointState()
        out.header.stamp = msg.header.stamp
        out.name = list(JOINT_NAMES)
        out.position = [float(v) for v in q_selected]
        self.pub.publish(out)

# =============================================================================
# PROVIDED - DO NOT EDIT. Already implemented; nothing below is yours to change.
# =============================================================================
TOL_SAME = 1e-6     # rad - two solutions closer than this in every angle are the same
TOL_WRIST = 1e-6    # rad - angle between the axes of joints 4 and 6 below which they are aligned

# Joint ranges (rad) of the xarm_description model of the Lite 6, one row per
# joint, [lower, upper].
JOINT_LIMITS = np.array([
    [-math.pi * 0.99, math.pi * 0.99],
    [-2.61799, 2.61799],
    [-0.061087, math.pi * 0.99],
    [-math.pi * 0.99, math.pi * 0.99],
    [-2.1642, 2.1642],
    [-math.pi * 0.99, math.pi * 0.99],
])


def transform_from_pose(msg) -> np.ndarray:
    """(4, 4) transform of a geometry_msgs/PoseStamped.

    The quaternion is normalised first, so a slightly off unit quaternion still
    gives a rotation matrix.
    """
    p, o = msg.pose.position, msg.pose.orientation
    n = math.sqrt(o.x * o.x + o.y * o.y + o.z * o.z + o.w * o.w)
    x, y, z, w = o.x / n, o.y / n, o.z / n, o.w / n
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = (p.x, p.y, p.z)
    return T


def main(args=None):
    """Entry point of ``ros2 run lite6_ik ik_node``."""
    if rclpy is None:
        raise SystemExit('ROS 2 is not available here: run this inside the container.')
    rclpy.init(args=args)
    node = None
    status = 0
    try:
        node = IkNode()
        node.get_logger().info('ik_node running: desired poses in, joint angles out')
        rclpy.spin(node)
    except NotImplementedError as e:
        print(f'\n{e}\nImplement it in lite6_ik/inverse_kinematics.py first.')
        status = 1
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return status


if __name__ == '__main__':
    raise SystemExit(main())
