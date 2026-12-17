"""Operator stop from any terminal (FR-08, T-08(c)).

    ros2 run lite6_challenge operador parar       stop all motion now; it stays stopped
    ros2 run lite6_challenge operador reativar    explicit re-enable (the next command retreats home)

Publishes on /lite6_galo/operador, which the game executor (play --robo, gui --robo, pick_place)
listens to. In the terminal of `play`, Ctrl+C during a robot move is also a stop; the GUI has its
own PARAR button.
"""
import sys
import time


def main(args=None):
    argv = sys.argv[1:] if args is None else args
    if not argv or argv[0] not in ('parar', 'reativar'):
        print(__doc__)
        return 2
    import rclpy
    from std_msgs.msg import String
    from lite6_challenge.executor import OPERATOR_TOPIC
    rclpy.init()
    node = rclpy.create_node('lite6_galo_operador')
    pub = node.create_publisher(String, OPERATOR_TOPIC, 10)
    end = time.monotonic() + 2.0
    while pub.get_subscription_count() == 0 and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    if pub.get_subscription_count() == 0:
        print('warning: no executor is listening (is the game running with --robo?)')
    for _ in range(3):                      # a few copies: a lost first message costs nothing
        pub.publish(String(data=argv[0]))
        rclpy.spin_once(node, timeout_sec=0.05)
    print(f'sent: {argv[0]}')
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
