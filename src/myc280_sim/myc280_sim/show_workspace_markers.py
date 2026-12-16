"""
JSON dosyasındaki çalışma alanı noktalarını okuyup RViz üzerinde mor küre işaretçileri olarak yayınlayan ROS 2 düğümü.
"""

#!/usr/bin/env python3

import json
import os
import sys

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import Point
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def purpleColor():
    return ColorRGBA(r=0.85, g=0.2, b=1.0, a=0.85)


def loadPurplePoints(jsonPath):
    with open(jsonPath, 'r', encoding='utf-8') as f:
        data = json.load(f)

    frameId = data.get('frame_id', 'base_footprint')
    markerSize = float(data.get('marker_size', 0.012))
    pointsData = data.get('points', [])

    pts = []
    cols = []
    for item in pointsData:
        status = item.get('status', '')
        if status and status != 'ikisi':
            continue
        pts.append(Point(x=float(item['x']), y=float(item['y']), z=float(item['z'])))
        cols.append(purpleColor())

    return frameId, markerSize, pts, cols


def buildMarkerMsg(frameId, markerSize, pts, cols, stampMsg):
    m = Marker()
    m.header.frame_id = frameId
    m.header.stamp = stampMsg
    m.ns = 'workspace_purple'
    m.id = 0
    m.type = Marker.SPHERE_LIST
    m.action = Marker.ADD
    m.scale.x = m.scale.y = m.scale.z = markerSize
    m.pose.orientation.w = 1.0
    m.points = pts
    m.colors = cols
    return m


def main():
    rclpy.init()
    node = rclpy.create_node('workspace_json_viewer')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    markerPub = node.create_publisher(MarkerArray, '/workspace_markers', qos)

    rawArgs = [a for a in sys.argv[1:] if not a.startswith('--')]
    jsonPath = rawArgs[0] if rawArgs else os.path.expanduser('~/myc280_ws/workspace_ikisi.json')

    frameId, markerSize, pts, cols = loadPurplePoints(jsonPath)
    markerMsg = buildMarkerMsg(frameId, markerSize, pts, cols, node.get_clock().now().to_msg())
    markerPub.publish(MarkerArray(markers=[markerMsg]))
    node.get_logger().info(f'{len(pts)} mor marker yayinlandi (frame: {frameId})')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()





"""
cd ~/myc280_ws
source /opt/ros/humble/setup.bash
source ~/myc280_ws/install/setup.bash
python3 src/myc280_sim/myc280_sim/wshow_workspace_markers.py ~/myc280_ws/workspace_ikisi.json
"""

