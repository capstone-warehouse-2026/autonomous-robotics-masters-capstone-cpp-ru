"""Add the fixed S2 crossing to a copy of a static single-TIAGo Webots world."""

import json
import math
import re


def add_crossing(world, manifest, spawn):
    cfg = manifest["crossing"]
    start = cfg["start_sim_s"]
    speed = cfg["speed_m_s"]
    x0, y0 = cfg["start_map_xy"]
    x1, y1 = cfg["end_map_xy"]
    sx, sy, sz = cfg["box_size_m"]
    if (not all(map(math.isfinite, [start, speed, x0, y0, x1, y1, sx, sy, sz]))
            or start < 0 or min(speed, sx, sy, sz) <= 0 or (x0, y0) == (x1, y1)):
        raise ValueError("Invalid S2 crossing")
    origin_x, origin_y, yaw = spawn
    if yaw != 0:
        raise ValueError("S2 currently requires a map anchored at yaw zero")
    wx0, wy0 = origin_x + x0, origin_y + y0
    wx1, wy1 = origin_x + x1, origin_y + y1
    args = " ".join(json.dumps(str(value)) for value in (start, speed, wx0, wy0, wx1, wy1))
    world, count = re.subn(r"(?m)^TiagoBase\s*\{", "DEF S2_TIAGO TiagoBase {", world)
    if count != 1:
        raise ValueError("S2 requires exactly one TIAGo in the source world")
    return world + f"""
Robot {{
  translation {wx0} {wy0} {sz / 2}
  name "s2_crossing"
  supervisor TRUE
  controller "<extern>"
  controllerArgs [ {args} ]
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 1 0.28 0.04
        roughness 0.85
        metalness 0
      }}
      geometry Box {{ size {sx} {sy} {sz} }}
    }}
  ]
  boundingObject Box {{ size {sx} {sy} {sz} }}
}}
"""
