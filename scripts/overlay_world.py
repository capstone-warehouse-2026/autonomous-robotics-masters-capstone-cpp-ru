"""Add the status overlay supervisor (simulation/controllers/status_overlay) to a Webots world copy."""

import re

OVERLAY = """
Robot {
  name "status_overlay"
  supervisor TRUE
  controller "<extern>"
}
"""


def add_overlay(world):
    # The robot has no shape and no physics; it only draws labels over the 3D view.
    if re.search(r'(?m)^\s*name\s+"status_overlay"\s*$', world):
        return world
    return world + OVERLAY
