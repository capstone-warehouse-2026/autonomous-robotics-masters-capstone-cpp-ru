"""Add the fixed S3 passage blockage to a copy of a static single-TIAGo Webots world."""

import json
import math
import re

# Until it closes the passage the barrier waits below the floor, where neither
# the LiDAR nor the RGB-D camera can see it.
HIDDEN_Z = -3.0


def add_blockage(world, manifest, spawn):
    cfg = manifest["blockage"]
    close = cfg["close_sim_s"]
    cx, cy = cfg["center_map_xy"]
    sx, sy, sz = cfg["box_size_m"]
    if (not all(map(math.isfinite, [close, cx, cy, sx, sy, sz]))
            or close <= 0 or min(sx, sy, sz) <= 0):
        raise ValueError("Invalid S3 blockage")
    origin_x, origin_y, yaw = spawn
    if yaw != 0:
        raise ValueError("S3 currently requires a map anchored at yaw zero")
    wx, wy = round(origin_x + cx, 4), round(origin_y + cy, 4)
    args = " ".join(json.dumps(str(value)) for value in (close, wx, wy, sz / 2))
    world, count = re.subn(r"(?m)^TiagoBase\s*\{", "DEF S3_TIAGO TiagoBase {", world)
    if count != 1:
        raise ValueError("S3 requires exactly one TIAGo in the source world")
    return world + f"""
Robot {{
  translation {wx} {wy} {HIDDEN_Z}
  name "s3_blockage"
  supervisor TRUE
  controller "<extern>"
  controllerArgs [ {args} ]
  children [
    Shape {{
      appearance PBRAppearance {{
        baseColor 0.85 0.1 0.1
        roughness 0.8
        metalness 0
      }}
      geometry Box {{ size {sx} {sy} {sz} }}
    }}
  ]
  boundingObject Box {{ size {sx} {sy} {sz} }}
}}
"""
