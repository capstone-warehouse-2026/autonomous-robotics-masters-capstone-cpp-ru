"""Close the S3 passage at a fixed simulation time and log the robot around it."""

import csv
import math
from pathlib import Path

from controller import Supervisor


def main():
    supervisor = Supervisor()
    barrier = supervisor.getSelf()
    args = barrier.getField("controllerArgs")
    close_time, x, y, z = (float(args.getMFString(i)) for i in range(4))
    tiago = supervisor.getFromDef("S3_TIAGO")
    translation = barrier.getField("translation")
    step_ms = int(supervisor.getBasicTimeStep())

    closed = False
    with Path("/s3-evidence/blockage.csv").open("w", newline="", buffering=1) as output:
        writer = csv.writer(output)
        writer.writerow(("sim_time", "closed", "barrier_world_x", "barrier_world_y",
                         "tiago_world_x", "tiago_world_y", "tiago_barrier_distance_m",
                         "barrier_contact"))
        last_sample = -1.0
        while supervisor.step(step_ms) != -1:
            now = supervisor.getTime()
            event = False
            if not closed and now >= close_time:
                translation.setSFVec3f([x, y, z])
                barrier.resetPhysics()
                closed = event = True
            # The barrier stands on the floor. Only above-floor contact is relevant.
            contact = closed and any(point.point[2] > 0.04 for point in barrier.getContactPoints())
            if event or contact or now - last_sample >= 0.1:
                robot_x, robot_y, _ = tiago.getPosition()
                writer.writerow((f"{now:.4f}", int(closed), f"{x:.4f}", f"{y:.4f}",
                                 f"{robot_x:.4f}", f"{robot_y:.4f}",
                                 f"{math.hypot(robot_x - x, robot_y - y):.4f}", int(contact)))
                last_sample = now


if __name__ == "__main__":
    main()
