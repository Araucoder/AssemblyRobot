# SPDX-License-Identifier: LGPL-2.1-or-later
"""Archivos de MoveIt 2: grupos de planificación, colisiones ignoradas, límites y lanzador."""

import xml.etree.ElementTree as ET

from . import RobotItems, SimulationFiles
from .ExportURDF import FOOTPRINT, isCommanded, isFixedToWorld, num, toText
from .UtilsRobot import RobotError, uniqueName

CONTACT = 0.1  # mm: eslabones que ya se tocan en la pose inicial


class Group:
    def __init__(self, name, joints, base=None, tip=None):
        self.name = name
        self.joints = joints
        self.base = base  # con base y punta es una cadena; si no, un conjunto de uniones
        self.tip = tip
        self.parent = None  # brazo que lleva esta pinza


def armJoints(model):
    """Articulaciones que puede mover MoveIt: con motor, por posición y que no son ruedas."""
    wheels = model.drive.joints if model.drive else []
    return [
        j for j in model.joints
        if isCommanded(j) and j not in wheels and j.settings.interface == "position"
    ]  # fmt: skip


def planningGroups(model):
    """Brazos (cadenas) y pinzas del robot.

    El brazo sigue desde la base mientras no se ramifica, o hasta el eslabón que lleva un marco,
    como tool0. Las articulaciones que quedan más allá forman la pinza.
    """
    movable = set(armJoints(model))
    if not movable:
        raise RobotError(
            "MoveIt necesita al menos una articulación con motor e interfaz de posición, aparte de "
            "las ruedas."
        )
    children = {}
    for joint in model.joints:
        children.setdefault(joint.parent, []).append(joint)
    tools = {}
    for frame in model.frames:
        if frame.kind == RobotItems.FRAME:
            tools.setdefault(frame.link, frame)

    def below(joint):
        found = [joint] if joint in movable else []
        for child in children.get(joint.child, []):
            found += below(child)
        return found

    def branches(link):
        return [j for j in children.get(link, []) if below(j)]

    groups, used = [], set()

    def walk(link, joints, base):
        """Recorre la cadena que empieza en `base` y pasa por `joints`."""
        while True:
            options = branches(link)
            if joints and link in tools:
                break
            if len(options) != 1:
                break
            joint = options[0]
            if joint in movable:
                joints.append(joint)
            link = joint.child
        options = branches(link)
        if not joints:
            for joint in options:
                walk(joint.child, [joint] if joint in movable else [], base)
            return
        tip = tools[link].name if link in tools else link.name
        arm = Group(uniqueName("arm", used), joints, base.name, tip)
        groups.append(arm)
        rest = [j for option in options for j in below(option)]
        if rest:
            gripper = Group(uniqueName("gripper", used), rest)
            gripper.parent = arm
            groups.append(gripper)

    walk(model.base, [], model.base)
    return groups


def _ignoredPairs(model):
    """[(eslabón, eslabón, motivo)] de los pares cuya colisión no hay que mirar."""
    rigid = {}
    for link in model.links:
        joint = link.parentJoint
        fixed = joint is not None and not joint.movable
        rigid[link] = rigid[joint.parent] if fixed and joint.parent in rigid else link
    for link in model.links:  # por si un hijo aparece antes que su padre
        joint = link.parentJoint
        while joint is not None and not joint.movable:
            rigid[link] = rigid[joint.parent]
            joint = rigid[link].parentJoint if rigid[link] is not link else None

    adjacent = set()
    for link in model.links:
        joint = link.parentJoint
        if joint is None or link.dummy:
            continue
        parent = joint.parent
        while parent.dummy:
            parent = parent.parentJoint.parent
        adjacent.add(frozenset((rigid[link], rigid[parent])))

    real = [link for link in model.links if not link.dummy]
    pairs = []
    for index, a in enumerate(real):
        for b in real[index + 1 :]:
            if rigid[a] is rigid[b] or frozenset((rigid[a], rigid[b])) in adjacent:
                pairs.append((a.name, b.name, "Adjacent"))
            elif _touching(a, b):
                pairs.append((a.name, b.name, "Default"))
    return pairs


def _touching(a, b):
    for first in a.leaves:
        box = first.shape.BoundBox
        box.enlarge(CONTACT)
        for second in b.leaves:
            if box.intersect(second.shape.BoundBox):
                if first.shape.distToShape(second.shape)[0] <= CONTACT:
                    return True
    return False


def srdf(model, groups, comment):
    root = ET.Element("robot", name=model.name)
    for group in groups:
        element = ET.SubElement(root, "group", name=group.name)
        if group.tip:
            ET.SubElement(element, "chain", base_link=group.base, tip_link=group.tip)
        else:
            for joint in group.joints:
                ET.SubElement(element, "joint", name=joint.name)
    for group in groups:
        state = ET.SubElement(root, "group_state", name="home", group=group.name)
        for joint in group.joints:
            low = joint.lower if joint.lower is not None else 0.0
            high = joint.upper if joint.upper is not None else 0.0
            value = min(max(0.0, low), high) * (0.001 if joint.linear else 1.0)
            ET.SubElement(state, "joint", name=joint.name, value=num(value))
    for group in groups:
        if group.parent is not None:
            link = next(j.parent for j in group.joints)
            ET.SubElement(root, "end_effector", name=group.name + "_tool", parent_link=link.name,
                          group=group.name, parent_group=group.parent.name)  # fmt: skip
    active = set(armJoints(model))
    for joint in model.movableJoints():
        if joint not in active and not joint.mimic:
            ET.SubElement(root, "passive_joint", name=joint.name)
    for a, b, reason in _ignoredPairs(model):
        ET.SubElement(root, "disable_collisions", link1=a, link2=b, reason=reason)
    return toText(root, comment)


def kinematicsYaml(model, groups):
    lines = []
    for group in groups:
        if group.tip is None:
            continue
        lines += [
            f"{group.name}:",
            "  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin",
            "  kinematics_solver_search_resolution: 0.005",
            "  kinematics_solver_timeout: 0.05",
        ]
        if len(group.joints) < 6:
            # Con menos de seis ejes no se puede elegir también la orientación.
            lines.append("  position_only_ik: true")
            model.log(
                "info",
                f"MoveIt: «{group.name}» tiene {len(group.joints)} ejes, así que las metas en RViz "
                "fijan la posición de la punta pero no su orientación.",
            )
    return "\n".join(lines) + "\n"


def limitsYaml(model):
    lines = [
        "default_velocity_scaling_factor: 0.5",
        "default_acceleration_scaling_factor: 0.5",
        "joint_limits:",
    ]
    for joint in armJoints(model):
        speed = joint.settings.velocity
        lines += [
            f"  {joint.name}:",
            "    has_velocity_limits: true",
            f"    max_velocity: {speed:.6f}",
            "    has_acceleration_limits: true",
            f"    max_acceleration: {speed * 2:.6f}",
        ]
    return "\n".join(lines) + "\n"


def controllersYaml(model):
    names = "\n".join(f"      - {j.name}" for j in armJoints(model))
    return f"""moveit_controller_manager: moveit_simple_controller_manager/MoveItSimpleControllerManager
moveit_simple_controller_manager:
  controller_names:
    - joint_trajectory_controller
  joint_trajectory_controller:
    type: FollowJointTrajectory
    action_ns: follow_joint_trajectory
    default: true
    joints:
{names}
trajectory_execution:
  allowed_execution_duration_scaling: 2.0
  allowed_goal_duration_margin: 1.0
  allowed_start_tolerance: 0.05
"""


def rviz(model, options, groups):
    if isFixedToWorld(model, options):
        frame = "world"
    else:
        frame = FOOTPRINT if model.drive else model.base.name
    extra = f"""    - Class: moveit_rviz_plugin/MotionPlanning
      Enabled: true
      Name: MotionPlanning
      Move Group Namespace: ""
      Planning Scene Topic: /monitored_planning_scene
      Robot Description: robot_description
      Planning Request:
        Planning Group: {groups[0].name}
        Query Goal State: true
        Query Start State: false
        Interactive Marker Size: 0.15
      Planned Path:
        Loop Animation: false
        Trajectory Topic: /display_planned_path
      Scene Robot:
        Show Robot Visual: true
"""
    # Sin RobotModel: MotionPlanning ya dibuja el robot.
    return SimulationFiles.rviz(frame, [], extra, model=False, distance=1.5)


def launch(model, package, main):
    return f'''"""Planificación de movimiento con MoveIt 2 sobre el robot simulado en Gazebo."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    share = get_package_share_directory("{package}")
    config = (
        MoveItConfigsBuilder("{model.name}", package_name="{package}")
        .robot_description(file_path="urdf/{main}")
        .robot_description_semantic(file_path="config/moveit/{model.name}.srdf")
        .robot_description_kinematics(file_path="config/moveit/kinematics.yaml")
        .joint_limits(file_path="config/moveit/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit/controllers.yaml")
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .planning_scene_monitor(
            publish_robot_description=False, publish_robot_description_semantic=True
        )
        .to_moveit_configs()
    )

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "gazebo.launch.py")),
                launch_arguments={{"rviz": "false"}}.items(),
            ),
        ]),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[config.to_dict(), {{"use_sim_time": True}}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(share, "rviz", "moveit.rviz")],
            parameters=[
                config.robot_description,
                config.robot_description_semantic,
                config.robot_description_kinematics,
                config.planning_pipelines,
                config.joint_limits,
                {{"use_sim_time": True}},
            ],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
'''


DEPENDS = [
    "moveit_configs_utils", "moveit_kinematics", "moveit_planners_ompl", "moveit_ros_move_group",
    "moveit_ros_visualization", "moveit_simple_controller_manager",
]  # fmt: skip
