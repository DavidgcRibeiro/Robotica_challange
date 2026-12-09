#!/usr/bin/env python3
"""LW3 E.3 - em cada periodo envia a solucao da IK para T_d(t_k). FORA do pacote lite6_velocity."""
import sys
import numpy as np
import rclpy
from lite6_velocity.velocity_control import (
    VelocityNode, circle_reference, inverse_kinematics, select_solution)


class IkNode(VelocityNode):
    def _on_timer(self):
        if self.state != 'running':
            return super()._on_timer()          # waiting / moving_to_start como no no original

        t = self._now() - self.t0
        if t >= self.t_total:
            self._stop('done')
            return
        q = self.q.copy()
        T_d, _ = circle_reference(t, self.c, self.r, self.alpha_dot)
        self._publish_reference(T_d)

        sol = select_solution(inverse_kinematics(T_d), q)   # solucao mais proxima de q
        if sol is None:
            self._stop('unreachable')
            return
        dq = (sol - q) / self.dt                              # velocidade implicita
        if np.max(np.abs(dq)) > self.qdot_max:                # mesma protecao do no original
            self.get_logger().warn(f't={t:.2f} dq={np.round(dq, 3)} q={np.round(q, 3)}')
            self._stop('too_fast')
            return
        self._send(sol, self.dt)                              # alvo = a propria solucao da IK


def main():
    rclpy.init(args=sys.argv)
    node = IkNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()