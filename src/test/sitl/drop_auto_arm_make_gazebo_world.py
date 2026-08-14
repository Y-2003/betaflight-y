#!/usr/bin/env python3
"""Create temporary Gazebo Harmonic worlds for drop-auto-arm tests."""

import argparse
import math
from pathlib import Path


DEFAULT_SOURCE = Path("/home/y/aeroloop_gazebo/worlds/betaloop_iris_betaflight_demo_harmonic.sdf")
DEFAULT_OUTPUT = Path("/tmp/betaloop_drop_1p5m_harmonic.sdf")
DEFAULT_SOURCE_POSE = "<pose>0 0 0.5 0 0 1.5708</pose>"
INCLUDE_MARKER = "    <!-- Include the iris model with Betaflight plugin -->\n"
IRIS_BOTTOM_OFFSET_M = 0.050
SUPPORT_THICKNESS_M = 0.02


def deg_to_rad(value):
    return value * math.pi / 180.0


def clamp_model_xml(height):
    return f"""    <model name=\"carrier_clamp\">
      <static>false</static>
      <pose>0 0 {height:.3f} 0 0 0</pose>
      <link name=\"clamp_link\">
        <gravity>false</gravity>
        <inertial>
          <mass>1000000.0</mass>
          <inertia>
            <ixx>1000000.0</ixx><ixy>0</ixy><ixz>0</ixz>
            <iyy>1000000.0</iyy><iyz>0</iyz><izz>1000000.0</izz>
          </inertia>
        </inertial>
        <visual name=\"clamp_visual\">
          <geometry><sphere><radius>0.025</radius></sphere></geometry>
          <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material>
        </visual>
      </link>
      <plugin filename=\"gz-sim-detachable-joint-system\" name=\"gz::sim::systems::DetachableJoint\">
        <parent_link>clamp_link</parent_link>
        <child_model>iris</child_model>
        <child_link>base_link</child_link>
        <detach_topic>/iris_clamp/detach</detach_topic>
        <attach_topic>/iris_clamp/attach</attach_topic>
        <output_topic>/iris_clamp/state</output_topic>
      </plugin>
    </model>

"""


def support_plane_xml(height, roll_deg, pitch_deg, yaw_deg, name,
                      size_x, size_y, thickness, bottom_offset):
    roll = deg_to_rad(roll_deg)
    pitch = deg_to_rad(pitch_deg)
    yaw = deg_to_rad(yaw_deg)
    # Place the top surface approximately under the model's lowest body collision.
    z = height - bottom_offset - thickness / 2.0
    return f"""    <model name=\"{name}\">
      <static>true</static>
      <pose>0 0 {z:.6f} {roll:.6f} {pitch:.6f} {yaw:.6f}</pose>
      <link name=\"link\">
        <collision name=\"collision\">
          <geometry>
            <box>
              <size>{size_x:.3f} {size_y:.3f} {thickness:.3f}</size>
            </box>
          </geometry>
          <surface>
            <friction>
              <ode>
                <mu>1.0</mu>
                <mu2>1.0</mu2>
              </ode>
            </friction>
            <contact>
              <ode>
                <max_vel>0.1</max_vel>
                <min_depth>0.0001</min_depth>
              </ode>
            </contact>
          </surface>
        </collision>
        <visual name=\"visual\">
          <geometry>
            <box>
              <size>{size_x:.3f} {size_y:.3f} {thickness:.3f}</size>
            </box>
          </geometry>
          <material>
            <ambient>0.2 0.45 0.75 0.55</ambient>
            <diffuse>0.2 0.45 0.75 0.55</diffuse>
          </material>
        </visual>
      </link>
    </model>

"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--height", type=float, default=1.5, help="release height in metres")
    parser.add_argument("--roll-deg", type=float, default=0.0, help="initial roll angle in degrees")
    parser.add_argument("--pitch-deg", type=float, default=0.0, help="initial pitch angle in degrees")
    parser.add_argument("--yaw-deg", type=float, default=90.00021045914971,
                        help="initial yaw angle in degrees; default preserves the source world")
    parser.add_argument("--clamp", action="store_true",
                        help="add a detachable static carrier clamp that holds iris until /iris_clamp/detach")
    parser.add_argument("--support-plane", action="store_true",
                        help="add a removable tilted support plane below iris")
    parser.add_argument("--support-name", default="release_support",
                        help="Gazebo model name for the removable support plane")
    parser.add_argument("--support-size-x", type=float, default=0.8,
                        help="support plane box size along local X in metres")
    parser.add_argument("--support-size-y", type=float, default=0.8,
                        help="support plane box size along local Y in metres")
    parser.add_argument("--support-thickness", type=float, default=SUPPORT_THICKNESS_M,
                        help="support plane thickness in metres")
    parser.add_argument("--bottom-offset", type=float, default=IRIS_BOTTOM_OFFSET_M,
                        help="approximate iris bottom offset below model origin in metres")
    parser.add_argument("--source", type=Path, default=DEFAULT_SOURCE, help="source SDF world")
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT, help="generated SDF path")
    args = parser.parse_args()

    text = args.source.read_text()
    target_pose = (
        f"<pose>0 0 {args.height:.3f} "
        f"{deg_to_rad(args.roll_deg):.6f} "
        f"{deg_to_rad(args.pitch_deg):.6f} "
        f"{deg_to_rad(args.yaw_deg):.6f}</pose>"
    )
    if DEFAULT_SOURCE_POSE not in text:
        raise SystemExit(f"source pose not found in {args.source}: {DEFAULT_SOURCE_POSE}")

    text = text.replace(DEFAULT_SOURCE_POSE, target_pose, 1)
    if args.support_plane:
        if INCLUDE_MARKER not in text:
            raise SystemExit(f"include marker not found in {args.source}")
        text = text.replace(
            INCLUDE_MARKER,
            support_plane_xml(
                args.height,
                args.roll_deg,
                args.pitch_deg,
                args.yaw_deg,
                args.support_name,
                args.support_size_x,
                args.support_size_y,
                args.support_thickness,
                args.bottom_offset,
            ) + INCLUDE_MARKER,
            1,
        )
    if args.clamp:
        if INCLUDE_MARKER not in text:
            raise SystemExit(f"include marker not found in {args.source}")
        text = text.replace(INCLUDE_MARKER, clamp_model_xml(args.height) + INCLUDE_MARKER, 1)

    args.output.write_text(text)
    print(args.output)


if __name__ == "__main__":
    main()
