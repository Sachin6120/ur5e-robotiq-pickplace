#!/usr/bin/env python3
"""CS3 RViz visualisation: the keep-out zone and the robot's own enclosures.

NAMING. **CS3** (virtual keep-out zones), not the historical **CS0.3**.

Publishes a `visualization_msgs/MarkerArray` on `/cs3_keepout_zone`, in the
declared zone frame, with transient-local durability so RViz picks it up
whenever it subscribes:

  * the keep-out box as a translucent cube plus a wireframe, so the zone is
    unambiguous even edge-on;
  * a text label carrying the zone's name, frame and bounds;
  * with `--capsules`, the conservative capsule enclosure of every modelled
    link at the LIVE measured joint state, coloured by its own clearance to
    the zone -- green clear of the margin, orange inside the margin, red
    touching or penetrating. This is what makes the demonstration honest: the
    viewer sees the approximated body the filter actually reasons about, not
    the robot mesh.

This tool is read-only with respect to the robot: it subscribes to
`/joint_states` and publishes markers. It commands nothing.

    python3 cs3_markers.py              # zone only
    python3 cs3_markers.py --capsules   # zone plus live enclosures
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import Point
from sensor_msgs.msg import JointState
from visualization_msgs.msg import Marker, MarkerArray

import cs03_common as C
import cs3_filter as F
import cs3_geometry as G

TOPIC = "/cs3_keepout_zone"
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def _marker(frame: str, namespace: str, ident: int, kind: int) -> Marker:
    marker = Marker()
    marker.header.frame_id = frame
    marker.ns = namespace
    marker.id = ident
    marker.type = kind
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    return marker


def zone_markers(zone: G.KeepOutZone) -> list:
    lower, upper = zone.bounds()
    centre = (lower + upper) / 2.0
    size = upper - lower

    body = _marker(zone.frame, "cs3_zone", 0, Marker.CUBE)
    body.pose.position.x, body.pose.position.y, body.pose.position.z = centre
    body.scale.x, body.scale.y, body.scale.z = size
    body.color.r, body.color.g, body.color.b, body.color.a = 0.85, 0.1, 0.1, 0.25

    wire = _marker(zone.frame, "cs3_zone", 1, Marker.LINE_LIST)
    wire.scale.x = 0.004
    wire.color.r, wire.color.g, wire.color.b, wire.color.a = 0.9, 0.05, 0.05, 1.0
    corners = [np.array([upper[0] if i & 1 else lower[0],
                         upper[1] if i & 2 else lower[1],
                         upper[2] if i & 4 else lower[2]]) for i in range(8)]
    for index in range(8):
        for bit in (1, 2, 4):
            if index & bit:
                continue
            for corner in (corners[index], corners[index | bit]):
                wire.points.append(Point(x=float(corner[0]), y=float(corner[1]),
                                         z=float(corner[2])))

    label = _marker(zone.frame, "cs3_zone", 2, Marker.TEXT_VIEW_FACING)
    label.pose.position.x = float(centre[0])
    label.pose.position.y = float(centre[1])
    label.pose.position.z = float(upper[2] + 0.06)
    label.scale.z = 0.035
    label.color.r = label.color.g = label.color.b = label.color.a = 1.0
    label.text = (f"{zone.name} (keep-out)  frame {zone.frame}\n"
                  f"x {lower[0]:.2f}..{upper[0]:.2f}  "
                  f"y {lower[1]:.2f}..{upper[1]:.2f}  "
                  f"z {lower[2]:.2f}..{upper[2]:.2f} m\n"
                  f"required margin {F.CLEARANCE_MARGIN_M:.3f} m")
    return [body, wire, label]


def capsule_markers(model: G.RobotModel, zone: G.KeepOutZone,
                    positions) -> list:
    """One thick line plus two end spheres per link, coloured by clearance."""
    out = []
    ident = 0
    for link, a, b, radius in model.capsules_in_base(positions):
        distance, _ = G.segment_box_distance(a, b, *zone.bounds())
        clearance = distance - radius
        if clearance <= 0.0:
            colour = (0.95, 0.05, 0.05)
        elif clearance <= F.CLEARANCE_MARGIN_M:
            colour = (1.0, 0.6, 0.0)
        else:
            colour = (0.1, 0.75, 0.3)
        axis = _marker(zone.frame, "cs3_enclosure", ident, Marker.LINE_LIST)
        ident += 1
        axis.scale.x = max(2.0 * radius, 1e-3)
        axis.color.r, axis.color.g, axis.color.b = colour
        axis.color.a = 0.35
        axis.points.append(Point(x=float(a[0]), y=float(a[1]), z=float(a[2])))
        axis.points.append(Point(x=float(b[0]), y=float(b[1]), z=float(b[2])))
        out.append(axis)
        for end in (a, b):
            cap = _marker(zone.frame, "cs3_enclosure", ident, Marker.SPHERE)
            ident += 1
            cap.pose.position.x = float(end[0])
            cap.pose.position.y = float(end[1])
            cap.pose.position.z = float(end[2])
            cap.scale.x = cap.scale.y = cap.scale.z = max(2.0 * radius, 1e-3)
            cap.color.r, cap.color.g, cap.color.b = colour
            cap.color.a = 0.35
            out.append(cap)
    return out


class ZonePublisher(Node):

    def __init__(self, show_capsules: bool, period_s: float):
        super().__init__("cs3_zone_markers")
        self.zone = F.CS3_ZONE
        self.model = G.load_model() if show_capsules else None
        self.show_capsules = show_capsules
        self.positions = list(C.load_p0())
        self.have_measurement = False
        self.publisher = self.create_publisher(MarkerArray, TOPIC, LATCHED)
        if show_capsules:
            self.create_subscription(JointState, C.TOPIC_JOINT_STATES,
                                     self._on_joint_state, 10)
        self.create_timer(period_s, self._publish)
        self._publish()

    def _on_joint_state(self, message: JointState) -> None:
        index = {name: i for i, name in enumerate(message.name)}
        if not all(joint in index for joint in C.ARM_JOINTS):
            return
        values = [float(message.position[index[joint]]) for joint in C.ARM_JOINTS]
        if all(math.isfinite(value) for value in values):
            self.positions = values
            self.have_measurement = True

    def _publish(self) -> None:
        array = MarkerArray()
        array.markers.extend(zone_markers(self.zone))
        if self.show_capsules and self.model is not None:
            array.markers.extend(capsule_markers(self.model, self.zone,
                                                 self.positions))
        stamp = self.get_clock().now().to_msg()
        for marker in array.markers:
            marker.header.stamp = stamp
        self.publisher.publish(array)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--capsules", action="store_true",
                        help="also draw the conservative link enclosures at the "
                             "live measured joint state")
    parser.add_argument("--period", type=float, default=0.2,
                        help="republish period in seconds")
    args = parser.parse_args()
    rclpy.init()
    node = ZonePublisher(args.capsules, args.period)
    node.get_logger().info(
        f"publishing {TOPIC} in frame {node.zone.frame}: "
        f"{node.zone.lower} .. {node.zone.upper}"
        + ("  (+ live link enclosures)" if args.capsules else ""))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
