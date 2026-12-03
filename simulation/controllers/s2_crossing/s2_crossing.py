"""Move the S2 obstacle on a fixed simulation-time schedule and log the encounter."""

import csv
import math
from pathlib import Path

from controller import Supervisor


def main():
    supervisor = Supervisor()
    obstacle = supervisor.getSelf()
    args = obstacle.getField("controllerArgs")
    start_time, speed, x0, y0, x1, y1 = (float(args.getMFString(i)) for i in range(6))
    tiago = supervisor.getFromDef("S2_TIAGO")
    translation = obstacle.getField("translation")
    z = translation.getSFVec3f()[2]
    length = math.hypot(x1 - x0, y1 - y0)
    step_ms = int(supervisor.getBasicTimeStep())

    with Path("/s2-evidence/crossing.csv").open("w", newline="", buffering=1) as output:
        writer = csv.writer(output)
        writer.writerow(("sim_time", "obstacle_world_x", "obstacle_world_y",
                         "tiago_world_x", "tiago_world_y", "obstacle_contact"))
        last_sample = -1.0
        while supervisor.step(step_ms) != -1:
            now = supervisor.getTime()
            fraction = min(1.0, max(0.0, (now - start_time) * speed / length))
            x = x0 + (x1 - x0) * fraction
            y = y0 + (y1 - y0) * fraction
            translation.setSFVec3f([x, y, z])
            # The box rests on the floor. Only above-floor contact is relevant.
            contact = any(point.point[2] > 0.04 for point in obstacle.getContactPoints())
            if contact or now - last_sample >= 0.04:
                robot_x, robot_y, _ = tiago.getPosition()
                writer.writerow((f"{now:.4f}", f"{x:.4f}", f"{y:.4f}",
                                 f"{robot_x:.4f}", f"{robot_y:.4f}", int(contact)))
                last_sample = now


if __name__ == "__main__":
    main()
