#!/usr/bin/env python3
"""Expand upstream URDF and scope its Gazebo plugin before spawn_model."""
import argparse
import xml.etree.ElementTree as ET

import xacro

parser = argparse.ArgumentParser()
parser.add_argument("source")
parser.add_argument("robot")
parser.add_argument("kind", choices=["camera", "lidar"])
args = parser.parse_args()
root = ET.fromstring(xacro.process_file(args.source).toxml())
plugin = root.find(".//sensor/plugin")
ET.SubElement(plugin, "robotNamespace").text = "/" + args.robot
if args.kind == "lidar":
    plugin.find("topicName").text = "velodyne_points"
    # The Velodyne plugin applies robotNamespace as its own TF prefix.
    plugin.find("frameName").text = "lidar"
else:
    plugin.find("frameName").text = args.robot + "/camera"
print(ET.tostring(root, encoding="unicode"))
