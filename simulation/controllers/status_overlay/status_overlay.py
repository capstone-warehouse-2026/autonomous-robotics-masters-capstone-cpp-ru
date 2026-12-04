"""Webots supervisor that draws what each course group is doing over the 3D view.

Reads /diagnostics, /mission/status and /localization/pose; publishes nothing and does not
read ground truth. Steps every 0.2 s of simulation time, so it barely slows Webots.
"""

import threading
import time

from controller import Supervisor
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseWithCovarianceStamped

from overlay_text import Board, lines

PERIOD_MS = 200
FONT = "Lucida Console"
SIZE = 0.055
# Bottom left: the top left corner is taken by the Webots camera window.
LEFT, TOP, SPACING = 0.01, 0.74, 0.033
# Webots labels have no background; a row of dark blocks under each line keeps it readable.
BACKDROP = "\u2588" * 100
TEXT_ID, BACKDROP_ID = 60, 80  # label ids of the lines and their backdrops; Webots ignores ids >= 100


def main():
    supervisor = Supervisor()
    basic = int(supervisor.getBasicTimeStep())
    period = max(basic, PERIOD_MS // basic * basic)

    rclpy.init(args=None)
    node = Node("status_overlay")
    board = Board()
    # Best effort subscribes to both reliable and best-effort publishers.
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(DiagnosticArray, "/diagnostics",
                             lambda message: board.diagnostics(message.status, time.monotonic()), qos)
    node.create_subscription(DiagnosticArray, "/mission/status",
                             lambda message: board.diagnostics(message.status, time.monotonic()), qos)
    node.create_subscription(
        PoseWithCovarianceStamped, "/localization/pose",
        lambda message: board.pose(message.header.stamp.sec + message.header.stamp.nanosec * 1e-9,
                                   message.pose.covariance, time.monotonic()), qos)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()

    shown = 0
    try:
        while supervisor.step(period) != -1:
            rows = lines(board, time.monotonic(), supervisor.getTime())
            for index, (text, colour) in enumerate(rows):
                y = TOP + index * SPACING
                supervisor.setLabel(BACKDROP_ID + index, BACKDROP[:len(text) + 1], LEFT, y, SIZE,
                                    0x000000, 0.45, FONT)
                supervisor.setLabel(TEXT_ID + index, text, LEFT, y, SIZE, colour, 0.0, FONT)
            for index in range(len(rows), shown):
                supervisor.setLabel(TEXT_ID + index, "", LEFT, TOP, SIZE, 0, 1.0, FONT)
                supervisor.setLabel(BACKDROP_ID + index, "", LEFT, TOP, SIZE, 0, 1.0, FONT)
            shown = len(rows)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
