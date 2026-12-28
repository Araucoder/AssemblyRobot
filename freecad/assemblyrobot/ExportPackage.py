# SPDX-License-Identifier: LGPL-2.1-or-later
"""Escribe un paquete de ROS 2 completo: descripción, mallas, controladores y lanzadores."""

import math
import os

import MeshPart
import Part

from . import ExportURDF as Urdf
from . import MoveItFiles, NavigationFiles, RobotCheck, SimulationFiles, Worlds
from .UtilsRobot import RobotError, sanitizeName


def packageName(robotName):
    """Nombre del paquete: <robot>_description, salvo si contiene «robot_description».

    controller_manager descarta los argumentos que contienen ese texto, incluida la ruta de
    controllers.yaml dentro del paquete, y entonces no carga ningún controlador en Gazebo.
    """
    name = sanitizeName(robotName, "robot")
    package = name + "_description"
    if "robot_description" in package:
        package = name.replace("robot_description", "robot") + "_model"
    return package


def _writeText(folder, path, text, written):
    full = os.path.join(folder, *path.split("/"))
    os.makedirs(os.path.dirname(full), exist_ok=True)
    with open(full, "w", encoding="utf-8", newline="\n") as file:
        file.write(text)
    written.append(path)


def _writeMesh(folder, path, leaves, frame, options, written):
    inverse = frame.inverse()
    shapes = []
    for leaf in leaves:
        shape = leaf.shape.copy()
        shape.Placement = inverse * shape.Placement
        shapes.append(shape)
    mesh = MeshPart.meshFromShape(
        Shape=Part.Compound(shapes),
        LinearDeflection=options.linearDeflection,
        AngularDeflection=math.radians(options.angularDeflection),
        Relative=False,
    )
    if mesh.CountFacets == 0:
        raise RobotError(f"No se pudo mallar «{path}».")
    full = os.path.join(folder, "meshes", *path.split("/"))
    os.makedirs(os.path.dirname(full), exist_ok=True)
    mesh.write(full)
    written.append("meshes/" + path)


def exportPackage(model, options, destination, progress=None):
    """Exporta `model` a `destination`/<paquete>. Devuelve (carpeta, archivos escritos)."""
    if model.errors:
        raise RobotError("\n".join(model.errors))
    if any(link.mass is None and not link.dummy for link in model.links):
        raise RobotError("Faltan las propiedades de masa de algún eslabón.")
    if not options.package:
        options.package = packageName(model.name)
    _checkOptions(model, options)
    # Antes de escribir nada, por si falta algo en el robot.
    allSensors = Urdf.simulatedSensors(model, options)
    navigation = NavigationFiles.NavigationSetup(model, allSensors) if options.navigation else None
    groups = MoveItFiles.planningGroups(model) if options.moveit else []
    worlds = _selectedWorlds(options, bool(allSensors))
    folder = os.path.join(destination, options.package)
    written, meshes = [], {}

    real = [link for link in model.links if not link.dummy]
    for index, link in enumerate(real):
        if progress and not progress(index, len(real), link.name):
            raise RobotError("Operación cancelada.")
        colors = {}
        for leaf in link.leaves:
            colors.setdefault(leaf.color, []).append(leaf)
        visual = []
        for number, (color, leaves) in enumerate(colors.items(), 1):
            suffix = f"_{number}" if len(colors) > 1 else ""
            path = f"visual/{link.name}{suffix}.stl"
            _writeMesh(folder, path, leaves, link.frame, options, written)
            visual.append((path, color))
        meshes[link] = {"visual": visual, "collision": None}
        solid = Urdf.collisionMeshLeaves(model, options, link)
        if solid:
            path = f"collision/{link.name}.stl"
            _writeMesh(folder, path, solid, link.frame, options, written)
            meshes[link]["collision"] = path

    if options.xacro:
        for name, text in Urdf.makeXacro(model, options, meshes).items():
            _writeText(folder, "urdf/" + name, text, written)
        main = f"{model.name}.urdf.xacro"
    else:
        main = f"{model.name}.urdf"
        _writeText(folder, "urdf/" + main, Urdf.makeUrdf(model, options, meshes), written)

    commanded = [j for j in model.joints if Urdf.isCommanded(j)]
    sensors = Urdf.simulatedSensors(model, options)
    hasGazebo = options.gazebo != Urdf.GAZEBO_NONE
    folders = ["launch", "meshes", "rviz", "urdf"]
    frame = "world" if Urdf.isFixedToWorld(model, options) else model.base.name
    frame = Urdf.FOOTPRINT if model.drive else frame
    _writeText(folder, "rviz/display.rviz", SimulationFiles.rviz(frame, []), written)
    _writeText(folder, "launch/display.launch.py", _displayLaunch(options, main), written)
    if hasGazebo:
        controllers = _controllers(model)
        if commanded or sensors:
            folders.append("config")
        if commanded:
            _writeText(
                folder, "config/controllers.yaml", _controllersYaml(model, controllers), written
            )
        if sensors:
            bridge = SimulationFiles.bridgeYaml(sensors)
            _writeText(folder, "config/bridge.yaml", bridge, written)
        frame = "odom" if model.drive else frame
        _writeText(folder, "rviz/gazebo.rviz", SimulationFiles.rviz(frame, sensors), written)
        _writeText(
            folder,
            "launch/gazebo.launch.py",
            _gazeboLaunch(model, options, main, _controllerNames(model, controllers)),
            written,
        )
    if navigation:
        for title, detail in RobotCheck.lidarFloorWarnings(model):
            model.log("aviso", f"{title}. {detail}")
        for path, text in {
            "config/slam.yaml": NavigationFiles.slamYaml(navigation),
            "config/nav2.yaml": NavigationFiles.nav2Yaml(navigation),
            "rviz/navigation.rviz": NavigationFiles.rviz(navigation, sensors),
            "launch/navigation.launch.py": NavigationFiles.launch(
                options.package, options.startWorld or "rooms"
            ),
        }.items():
            _writeText(folder, path, text, written)
    if groups:
        note = Urdf.comment(model)
        for path, text in {
            f"config/moveit/{model.name}.srdf": MoveItFiles.srdf(model, groups, note),
            "config/moveit/kinematics.yaml": MoveItFiles.kinematicsYaml(model, groups),
            "config/moveit/joint_limits.yaml": MoveItFiles.limitsYaml(model),
            "config/moveit/controllers.yaml": MoveItFiles.controllersYaml(model),
            "rviz/moveit.rviz": MoveItFiles.rviz(model, options, groups),
            "launch/moveit.launch.py": MoveItFiles.launch(model, options.package, main),
        }.items():
            _writeText(folder, path, text, written)
    if worlds:
        folders.append("worlds")
    for world in worlds:
        written += Worlds.exportWorld(world, folder, model.name, model.log)
    _writeText(folder, "package.xml", _packageXml(model, options, bool(commanded)), written)
    _writeText(folder, "CMakeLists.txt", _cmake(options, sorted(folders)), written)
    if progress:
        progress(len(real), len(real), "")
    return folder, written


# ---------------------------------------------------------------------------------------------
# Archivos de texto del paquete

_CONTROLLERS = {
    "position": ("joint_trajectory_controller", "joint_trajectory_controller/JointTrajectoryController"),
    "velocity": ("velocity_controller", "velocity_controllers/JointGroupVelocityController"),
    "effort": ("effort_controller", "effort_controllers/JointGroupEffortController"),
}  # fmt: skip


def _selectedWorlds(options, sensors):
    """Mundos elegidos, más los que hacen falta para probar los sensores y la navegación."""
    if options.gazebo != Urdf.GAZEBO_SIM:
        if options.worlds:
            raise RobotError("Los mundos solo se exportan para Gazebo Sim.")
        return []
    names = list(options.worlds)
    if options.startWorld and options.startWorld not in names:
        raise RobotError(f"El mundo inicial «{options.startWorld}» no está entre los elegidos.")
    names += ["sensors"] if sensors else []
    names += ["rooms"] if options.navigation else []
    return [Worlds.findWorld(name) for name in dict.fromkeys(names)]


def _checkOptions(model, options):
    if (options.navigation or options.moveit) and options.gazebo != Urdf.GAZEBO_SIM:
        raise RobotError("La navegación y MoveIt necesitan Gazebo Sim.")
    if model.drive and options.collision == "none" and options.gazebo != Urdf.GAZEBO_NONE:
        raise RobotError("Un robot con ruedas necesita colisiones para apoyarse en el suelo.")
    if options.gazebo == Urdf.GAZEBO_CLASSIC and any(f.isSensor for f in model.frames):
        model.log(
            "aviso",
            "Los sensores solo se simulan en Gazebo Sim: para Classic se exportan sus marcos.",
        )


def _controllerNames(model, controllers):
    return list(controllers) + ([Urdf.DRIVE_CONTROLLER] if model.drive else [])


def _controllers(model):
    """{nombre: (tipo, interfaz, uniones)}, un controlador por interfaz de mando."""
    wheels = model.drive.joints if model.drive else []
    joints = [j for j in model.joints if Urdf.isCommanded(j) and j not in wheels]
    result = {}
    for interface, (name, kind) in _CONTROLLERS.items():
        names = [j.name for j in joints if j.settings.interface == interface]
        if names:
            result[name] = (kind, interface, names)
    return result


def _controllersYaml(model, controllers):
    lines = [
        "controller_manager:",
        "  ros__parameters:",
        "    update_rate: 100",
        "    joint_state_broadcaster:",
        "      type: joint_state_broadcaster/JointStateBroadcaster",
    ]
    for name, (kind, _, _) in controllers.items():
        lines += [f"    {name}:", f"      type: {kind}"]
    if model.drive:
        kind = "diff_drive_controller/DiffDriveController"
        lines += [f"    {Urdf.DRIVE_CONTROLLER}:", f"      type: {kind}"]
        lines += ["", *SimulationFiles.driveYaml(model.drive)]
    for name, (_, interface, joints) in controllers.items():
        lines += ["", f"{name}:", "  ros__parameters:", "    joints:"]
        lines += [f"      - {joint}" for joint in joints]
        if interface == "position":
            lines += [
                "    command_interfaces:",
                "      - position",
                "    state_interfaces:",
                "      - position",
                "      - velocity",
                # Permite mover solo el brazo o solo la pinza, como hace MoveIt.
                "    allow_partial_joints_goal: true",
            ]
    return "\n".join(lines) + "\n"


def _packageXml(model, options, control):
    depends = [
        "joint_state_publisher_gui", "launch", "launch_ros", "robot_state_publisher", "rviz2",
        "xacro",
    ]  # fmt: skip
    if options.gazebo == Urdf.GAZEBO_SIM:
        depends += ["ros_gz_bridge", "ros_gz_sim"] + (["gz_ros2_control"] if control else [])
    elif options.gazebo == Urdf.GAZEBO_CLASSIC:
        depends += ["gazebo_ros"] + (["gazebo_ros2_control"] if control else [])
    if options.gazebo != Urdf.GAZEBO_NONE and control:
        depends += ["controller_manager", "joint_state_broadcaster"]
        for kind, _, _ in _controllers(model).values():
            depends.append(kind.split("/")[0])
        if model.drive:
            depends.append("diff_drive_controller")
    if options.navigation:
        depends += NavigationFiles.DEPENDS
    if options.moveit:
        depends += MoveItFiles.DEPENDS
    items = "\n".join(f"  <exec_depend>{d}</exec_depend>" for d in sorted(set(depends)))
    return f"""<?xml version="1.0"?>
<package format="3">
  <name>{options.package}</name>
  <version>0.1.0</version>
  <description>Descripción del robot {model.name}, exportada desde FreeCAD con AssemblyRobot</description>
  <maintainer email="todo@example.com">TODO</maintainer>
  <license>TODO</license>

  <buildtool_depend>ament_cmake</buildtool_depend>

{items}

  <export>
    <build_type>ament_cmake</build_type>
  </export>
</package>
"""


def _cmake(options, folders):
    return f"""cmake_minimum_required(VERSION 3.8)
project({options.package})

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY {" ".join(folders)}
  DESTINATION share/${{PROJECT_NAME}}
)

ament_package()
"""


def _displayLaunch(options, main):
    extra = ', " use_gazebo:=false"' if options.xacro and options.gazebo != "none" else ""
    return f'''"""Muestra el robot en RViz con deslizadores para mover las articulaciones."""

from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare("{options.package}")
    model = PathJoinSubstitution([share, "urdf", "{main}"])
    description = ParameterValue(Command(["xacro ", model{extra}]), value_type=str)

    return LaunchDescription([
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{{"robot_description": description}}],
        ),
        Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", PathJoinSubstitution([share, "rviz", "display.rviz"])],
        ),
    ])
'''


_OPEN_WORLD = '''def openWorld(context):
    """Abre el mundo elegido y añade su carpeta a las rutas donde Gazebo busca modelos."""
    worlds = os.path.join(get_package_share_directory("PACKAGE"), "worlds")
    world = LaunchConfiguration("world").perform(context)
    name = world.removesuffix(".sdf")
    for path in (
        os.path.join(worlds, name, name + ".sdf"),
        os.path.join(worlds, name + ".sdf"),
        os.path.abspath(world),
    ):
        if os.path.isfile(path):
            world = path
            break
    folder = os.path.dirname(world)
    paths = [folder, os.path.join(folder, "models")] if folder else []
    simulator = get_package_share_directory("ros_gz_sim")
    return [
        *(AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", path) for path in paths),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(simulator, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": ["-r ", world]}.items(),
        ),
    ]


'''


def _gazeboLaunch(model, options, main, controllers):
    sim = options.gazebo == Urdf.GAZEBO_SIM
    height = "0.0" if Urdf.isFixedToWorld(model, options) else "0.01" if model.drive else "0.1"
    sensors = Urdf.simulatedSensors(model, options)
    if sim:
        variable, simPackage, simLaunch = "GZ_SIM_RESOURCE_PATH", "ros_gz_sim", "gz_sim.launch.py"
        spawnPackage, spawnExecutable, nameFlag = "ros_gz_sim", "create", "-name"
    else:
        variable, simPackage, simLaunch = "GAZEBO_MODEL_PATH", "gazebo_ros", "gazebo.launch.py"
        spawnPackage, spawnExecutable, nameFlag = "gazebo_ros", "spawn_entity.py", "-entity"
    bridge = ""
    if sensors:
        bridge = '''        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            parameters=[{"config_file": os.path.join(share, "config", "bridge.yaml")}],
        ),
'''
    elif sim:
        bridge = '''        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        ),
'''
    names = (["joint_state_broadcaster"] + controllers) if controllers else []
    spawners = ""
    if names:
        spawners = f'''        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments={names!r},
            ),
        ])),
'''.replace("'", '"')
    eventImports = ""
    if names:
        eventImports = "from launch.event_handlers import OnProcessExit\n"
    actions = [
        "AppendEnvironmentVariable", "DeclareLaunchArgument", "IncludeLaunchDescription",
    ]  # fmt: skip
    world = opener = ""
    simulator = f'    simulator = get_package_share_directory("{simPackage}")\n'
    start = f'''        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(simulator, "launch", "{simLaunch}")),
        ),
'''
    if sim:
        actions.append("OpaqueFunction")
        default = options.startWorld or ("sensors" if sensors else "empty.sdf")
        world = f'''        DeclareLaunchArgument(
            "world",
            default_value="{default}",
            description="Nombre de un mundo de worlds/ o ruta de un archivo .sdf",
        ),
'''
        start = "        OpaqueFunction(function=openWorld),\n"
        simulator = ""
        opener = _OPEN_WORLD.replace("PACKAGE", options.package)
    if names:
        actions.append("RegisterEventHandler")
    return f'''"""Carga el robot en Gazebo{" con ros2_control" if names else ""}."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import {", ".join(actions)}
from launch.conditions import IfCondition
{eventImports}from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


{opener}def generate_launch_description():
    share = get_package_share_directory("{options.package}")
{simulator}    model = os.path.join(share, "urdf", "{main}")
    description = ParameterValue(Command(["xacro ", model]), value_type=str)

    spawn = Node(
        package="{spawnPackage}",
        executable="{spawnExecutable}",
        arguments=[
            "-topic", "robot_description",
            "{nameFlag}", "{model.name}",
            "-x", LaunchConfiguration("x"),
            "-y", LaunchConfiguration("y"),
            "-z", LaunchConfiguration("z"),
            "-Y", LaunchConfiguration("yaw"),
        ],
    )

    return LaunchDescription([
{world}        DeclareLaunchArgument("rviz", default_value="false"),
        # Dónde aparece el robot, en metros y radianes.
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="{height}"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        # Gazebo busca las mallas package:// a partir de esta carpeta.
        AppendEnvironmentVariable("{variable}", os.path.dirname(share)),
{start}        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{{"robot_description": description, "use_sim_time": True}}],
        ),
{bridge}        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(share, "rviz", "gazebo.rviz")],
            parameters=[{{"use_sim_time": True}}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
        spawn,
{spawners}    ])
'''

