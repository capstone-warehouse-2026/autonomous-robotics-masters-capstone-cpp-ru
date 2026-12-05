"""Drive the mapping pass using wheel/IMU odometry and record the live SLAM map."""

import math
from pathlib import Path
import sys
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile


# Start-relative survey routes. test_1 covers the west aisle, north perimeter and east approaches.
ROUTES = {
    "test_0": [(10.8, 0.0), (5.4, 0.0), (0.0, 0.0)],
    "test_1": [
        (0.0, 6.4), (1.4, 2.6), (4.4, 2.4), (4.8, 3.2), (10.0, 3.2),
        (10.6, 9.4), (10.0, 9.6), (17.4, 9.6), (13.2, 9.6), (13.2, 3.2),
        (14.2, -1.4), (11.2, -0.2), (11.0, 0.6), (11.0, 3.2), (3.4, 3.2),
        (3.0, 2.6), (0.0, 2.2), (0.0, 0.0),
    ],
}


def save_map(grid, directory, layout):
    w, h = grid.info.width, grid.info.height
    pixels = bytes(205 if value < 0 else 0 if value >= 65 else 254
                   for row in reversed(range(h)) for value in grid.data[row*w:(row+1)*w])
    (directory / f"{layout}.pgm").write_bytes(f"P5\n{w} {h}\n255\n".encode() + pixels)
    origin = grid.info.origin.position
    (directory / f"{layout}.yaml").write_text(
        f"image: {layout}.pgm\nmode: trinary\nresolution: {grid.info.resolution:.6f}\n"
        f"origin: [{origin.x}, {origin.y}, 0.0]\nnegate: 0\n"
        "occupied_thresh: 0.65\nfree_thresh: 0.196\n"
    )
    print(f"Saved SLAM map {w} x {h}, known={sum(value != 205 for value in pixels)}")


def main():
    layout, output = sys.argv[1:]
    rclpy.init(args=["--ros-args", "-p", "use_sim_time:=true"])
    node = rclpy.create_node("s1_mapping_driver")
    pose = None
    grid = None
    latest_odom = 0.0

    def receive_odom(msg):
        nonlocal pose, latest_odom
        point = msg.pose.pose.position
        q = msg.pose.pose.orientation
        pose = point.x, point.y, 2 * math.atan2(q.z, q.w)
        latest_odom = time.monotonic()

    def receive_map(msg):
        nonlocal grid
        grid = msg

    node.create_subscription(Odometry, "/state/odom", receive_odom, 10)
    node.create_subscription(OccupancyGrid, "/map", receive_map,
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    publisher = node.create_publisher(TwistStamped, "/control/cmd_vel_raw", 1)

    def command(v=0.0, w=0.0):
        msg = TwistStamped()
        msg.header.frame_id = "base_link"
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x = v
        msg.twist.angular.z = w
        publisher.publish(msg)

    def spin_for(seconds):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)

    try:
        deadline = time.monotonic() + 45
        while pose is None or grid is None:
            if time.monotonic() >= deadline:
                raise RuntimeError("SLAM did not produce its first map with odometry")
            spin_for(0.1)
        print("Initial map ready; beginning survey")
        for gx, gy in ROUTES[layout]:
            deadline = time.monotonic() + 100
            while time.monotonic() < deadline:
                spin_for(0.04)
                if time.monotonic() - latest_odom > 0.25:
                    command()
                    continue
                x, y, yaw = pose
                distance = math.hypot(gx - x, gy - y)
                if distance < 0.13:
                    print(f"Reached {gx:g}, {gy:g} at {x:.2f}, {y:.2f}")
                    break
                heading = math.remainder(math.atan2(gy - y, gx - x) - yaw, 2 * math.pi)
                command(min(0.38, distance) if abs(heading) < 0.20 else 0.0,
                        max(-0.75, min(0.75, 1.8 * heading)))
            else:
                raise RuntimeError(f"survey waypoint stalled: target={(gx, gy)}, pose={pose}")
    finally:
        command()
        spin_for(3.0)
        if grid is not None:
            save_map(grid, Path(output), layout)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
