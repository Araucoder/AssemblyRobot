# SPDX-License-Identifier: LGPL-2.1-or-later
"""Archivos de simulación: puente de tópicos, mundo de Gazebo, tracción y RViz."""

from . import RobotItems
from .ExportURDF import DRIVE_CONTROLLER, FOOTPRINT


def sensorTopics(frame):
    """[(tópico, tipo de ROS, tipo de Gazebo)] que publica un sensor en Gazebo Sim."""
    topic = frame.item.Topic.strip("/ ")
    image = ("sensor_msgs/msg/Image", "gz.msgs.Image")
    info = ("sensor_msgs/msg/CameraInfo", "gz.msgs.CameraInfo")
    if frame.kind == RobotItems.LIDAR:
        return [(topic, "sensor_msgs/msg/LaserScan", "gz.msgs.LaserScan")]
    if frame.kind == RobotItems.IMU:
        return [(topic, "sensor_msgs/msg/Imu", "gz.msgs.IMU")]
    if frame.kind == RobotItems.CAMERA:
        # Gazebo publica la calibración junto a la imagen, cambiando el último tramo.
        parent = topic.rpartition("/")[0]
        return [(topic, *image), (f"{parent}/camera_info".lstrip("/"), *info)]
    return [
        (f"{topic}/image", *image),
        (f"{topic}/depth_image", *image),
        (f"{topic}/camera_info", *info),
        (f"{topic}/points", "sensor_msgs/msg/PointCloud2", "gz.msgs.PointCloudPacked"),
    ]


def bridgeYaml(sensors):
    topics = [("clock", "rosgraph_msgs/msg/Clock", "gz.msgs.Clock")]
    for frame in sensors:
        topics += [t for t in sensorTopics(frame) if t not in topics]
    lines = []
    for topic, ros, gz in topics:
        lines += [
            f"- ros_topic_name: /{topic}",
            f"  gz_topic_name: /{topic}",
            f"  ros_type_name: {ros}",
            f"  gz_type_name: {gz}",
            "  direction: GZ_TO_ROS",
        ]
    return "\n".join(lines) + "\n"


def driveYaml(drive):
    def names(joints):
        return "[" + ", ".join(j.name for j in joints) + "]"

    def limits(axis, speed, acceleration):
        return [
            f"    {axis}.max_velocity: {speed:.6f}",
            f"    {axis}.min_velocity: {-speed:.6f}",
            f"    {axis}.max_acceleration: {acceleration:.6f}",
            f"    {axis}.max_deceleration: {-acceleration:.6f}",
        ]

    item = drive.item
    return [
        f"{DRIVE_CONTROLLER}:",
        "  ros__parameters:",
        f"    left_wheel_names: {names(drive.left)}",
        f"    right_wheel_names: {names(drive.right)}",
        f"    wheel_radius: {drive.radius / 1000:.6f}",
        f"    wheel_separation: {drive.separation / 1000:.6f}",
<<<<<<< HEAD
        f"    wheel_separation_multiplier: {drive.turnCorrection:.6f}",
=======
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
        "    odom_frame_id: odom",
        f"    base_frame_id: {FOOTPRINT}",
        "    enable_odom_tf: true",
        "    publish_rate: 50.0",
        "    cmd_vel_timeout: 0.5",
        "    pose_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]",
        "    twist_covariance_diagonal: [0.001, 0.001, 0.001, 0.001, 0.001, 0.01]",
        *limits("linear.x", drive.maxLinear, item.MaxLinearAcceleration),
        *limits("angular.z", drive.maxAngular, item.MaxAngularAcceleration),
    ]


def _box(name, pose, size, color):
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="link">
        <collision name="collision"><geometry><box><size>{size}</size></box></geometry></collision>
        <visual name="visual">
          <geometry><box><size>{size}</size></box></geometry>
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>
"""


<<<<<<< HEAD
def world(name, boxes):
    """Mundo de Gazebo con suelo, luz y cajas fijas: [(nombre, pose, tamaño, color)].

    El mundo vacío de Gazebo no carga los sistemas de sensores ni tiene nada que detectar.
    """
    models = "".join(_box(*box) for box in boxes)
    return f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="{name}">
=======
# El mundo vacío de Gazebo no carga los sistemas de sensores ni tiene nada que detectar.
WORLD = f"""<?xml version="1.0"?>
<sdf version="1.9">
  <world name="sensors">
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    <physics name="1ms" type="ignored">
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-contact-system" name="gz::sim::systems::Contact"/>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>100 100</size></plane></geometry>
          <material><ambient>0.8 0.8 0.8 1</ambient><diffuse>0.8 0.8 0.8 1</diffuse></material>
        </visual>
      </link>
    </model>
<<<<<<< HEAD
{models}  </world>
</sdf>
"""


_WALL, _DOOR, _RED = "0.7 0.4 0.2 1", "0.3 0.5 0.7 1", "0.8 0.2 0.2 1"
SENSORS_WORLD = [
    ("wall_front", "3 0 0.5 0 0 0", "0.1 6 1", _WALL),
    ("wall_left", "0 3 0.5 0 0 0", "6 0.1 1", _DOOR),
    ("box", "1.8 -1.2 0.4 0 0 0.4", "0.5 0.5 0.8", _RED),
]
# Dos habitaciones de 3 x 4 m unidas por una puerta. El robot aparece en la primera.
ROOMS_WORLD = [
    ("wall_back", "-1.5 0 0.4 0 0 0", "0.1 4.1 0.8", _WALL),
    ("wall_front", "4.5 0 0.4 0 0 0", "0.1 4.1 0.8", _WALL),
    ("wall_left", "1.5 2 0.4 0 0 0", "6 0.1 0.8", _WALL),
    ("wall_right", "1.5 -2 0.4 0 0 0", "6 0.1 0.8", _WALL),
    ("wall_middle_left", "1.5 1.25 0.4 0 0 0", "0.1 1.5 0.8", _DOOR),
    ("wall_middle_right", "1.5 -1.25 0.4 0 0 0", "0.1 1.5 0.8", _DOOR),
    ("box", "3.2 0.7 0.3 0 0 0.4", "0.5 0.4 0.6", _RED),
    ("column", "0.4 1.2 0.4 0 0 0", "0.25 0.25 0.8", _RED),
]

=======
{_box("wall_front", "3 0 0.5 0 0 0", "0.1 6 1", "0.7 0.4 0.2 1")}\
{_box("wall_left", "0 3 0.5 0 0 0", "6 0.1 1", "0.3 0.5 0.7 1")}\
{_box("box", "1.8 -1.2 0.4 0 0 0.4", "0.5 0.5 0.8", "0.8 0.2 0.2 1")}\
  </world>
</sdf>
"""

>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
_RVIZ_DISPLAYS = {
    "sensor_msgs/msg/LaserScan": "LaserScan",
    "sensor_msgs/msg/Image": "Image",
    "sensor_msgs/msg/PointCloud2": "PointCloud2",
}


<<<<<<< HEAD
def rviz(fixedFrame, sensors, extra="", tools="", model=True, distance=2):
    """Configuración de RViz. `extra` y `tools` añaden visualizaciones y herramientas."""
    robot = """    - Class: rviz_default_plugins/RobotModel
      Description Source: Topic
      Description Topic:
        Value: /robot_description
      Enabled: true
      Name: RobotModel
""" if model else ""
=======
def rviz(fixedFrame, sensors):
    extra = ""
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
    for frame in sensors:
        for topic, ros, _ in sensorTopics(frame):
            if ros not in _RVIZ_DISPLAYS or topic.endswith("depth_image"):
                continue
            extra += f"""    - Class: rviz_default_plugins/{_RVIZ_DISPLAYS[ros]}
      Enabled: true
      Name: {topic}
      Topic:
        Value: /{topic}
"""
            if ros.endswith("LaserScan"):
                extra += "      Size (m): 0.04\n"
    return f"""Visualization Manager:
  Displays:
    - Class: rviz_default_plugins/Grid
      Enabled: true
      Name: Grid
<<<<<<< HEAD
{robot}    - Class: rviz_default_plugins/TF
=======
    - Class: rviz_default_plugins/RobotModel
      Description Source: Topic
      Description Topic:
        Value: /robot_description
      Enabled: true
      Name: RobotModel
    - Class: rviz_default_plugins/TF
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
      Enabled: false
      Name: TF
{extra}  Global Options:
    Fixed Frame: {fixedFrame}
  Tools:
    - Class: rviz_default_plugins/MoveCamera
<<<<<<< HEAD
{tools}  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: {distance}
=======
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Distance: 2
>>>>>>> d83ae4922c55531dde911bfe2dbfaf16b929767e
      Pitch: 0.5
      Yaw: 0.8
"""
