"""Keyboard controls for live SLAM mapping through the safety monitor."""
import sys
from pathlib import Path

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid
from python_qt_binding.QtCore import QEvent, Qt, QTimer
from python_qt_binding.QtWidgets import QApplication, QLabel, QPushButton, QVBoxLayout, QWidget
from rclpy.qos import DurabilityPolicy, QoSProfile

from drive_s1_mapping import save_map


FORWARD = {Qt.Key_W, Qt.Key_Up}
LEFT = {Qt.Key_A, Qt.Key_Left}
RIGHT = {Qt.Key_D, Qt.Key_Right}
STOP = {Qt.Key_S, Qt.Key_Down, Qt.Key_Space}
MOTION = FORWARD | LEFT | RIGHT


class MappingControls(QWidget):
    def __init__(self, node, layout, directory):
        super().__init__()
        self.node = node
        self.layout = layout
        self.directory = directory
        self.keys = set()
        self.grid = None
        self.setWindowTitle("SLAM — ручное управление TIAGo")
        self.setFocusPolicy(Qt.StrongFocus)
        self.publisher = node.create_publisher(TwistStamped, "/control/cmd_vel_raw", 1)
        node.create_subscription(
            OccupancyGrid, "/map", self.receive_map,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

        panel = QVBoxLayout(self)
        panel.addWidget(QLabel("Удерживайте W / ↑ для движения вперёд, A / ← и D / → для поворота."))
        panel.addWidget(QLabel("Отпустите клавиши или нажмите S / ↓ / пробел, чтобы остановиться."))
        panel.addWidget(QLabel("Сначала остановитесь, затем сохраните карту."))
        self.status = QLabel("Ожидание карты SLAM")
        panel.addWidget(self.status)
        save = QPushButton("Сохранить карту")
        save.setFocusPolicy(Qt.NoFocus)
        save.clicked.connect(self.save)
        panel.addWidget(save)

        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update)
        self.timer.start(40)

    def receive_map(self, grid):
        first = self.grid is None
        self.grid = grid
        if first:
            self.status.setText("SLAM готов. Карта обновляется в RViz.")

    def keyPressEvent(self, event):
        key = event.key()
        if key in STOP:
            self.keys.clear()
            self.send_stop()
        elif key in MOTION:
            if not event.isAutoRepeat():
                self.keys.add(key)
        else:
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat():
            self.keys.discard(event.key())

    def changeEvent(self, event):
        if event.type() == QEvent.ActivationChange and not self.isActiveWindow():
            self.keys.clear()
        super().changeEvent(event)

    def publish(self, forward=0.0, turn=0.0):
        msg = TwistStamped()
        msg.header.frame_id = "base_link"
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.twist.linear.x = forward
        msg.twist.angular.z = turn
        self.publisher.publish(msg)

    def send_stop(self):
        self.publish()

    def update(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        if not self.isActiveWindow() or self.grid is None:
            self.keys.clear()
        forward = 0.45 if self.keys & FORWARD else 0.0
        turn = 0.55 * (bool(self.keys & LEFT) - bool(self.keys & RIGHT))
        self.publish(forward, turn)

    def save(self):
        self.keys.clear()
        self.send_stop()
        if self.grid is None:
            self.status.setText("Карта ещё не получена.")
            return
        save_map(self.grid, self.directory, self.layout)
        self.status.setText(f"Сохранено: {self.layout}.yaml и {self.layout}.pgm")

    def closeEvent(self, event):
        self.keys.clear()
        self.send_stop()
        super().closeEvent(event)


def main():
    layout, output = sys.argv[1:]
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    node = rclpy.create_node("s1_mapping_keyboard")
    app = QApplication([])
    controls = MappingControls(node, layout, Path(output))
    controls.show()
    controls.setFocus()
    try:
        app.exec_()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
