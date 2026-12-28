# SPDX-License-Identifier: LGPL-2.1-or-later
"""Archivos para que el robot haga mapas (slam_toolbox) y navegue solo (Nav2).

La huella, las velocidades y las distancias se ajustan al tamaño del robot, porque los valores
habituales de Nav2 están pensados para uno de medio metro.
"""

import math

from . import RobotItems, SimulationFiles
from .ExportURDF import FOOTPRINT
from .UtilsRobot import RobotError

MARGIN = 0.005  # m: holgura alrededor de la huella


def _hull(points):
    """Envolvente convexa en sentido antihorario."""
    points = sorted(set(points))

    def half(items):
        chain = []
        for p in items:
            while len(chain) > 1:
                (ax, ay), (bx, by) = chain[-2:]
                if (bx - ax) * (p[1] - ay) - (by - ay) * (p[0] - ax) > 0:
                    break
                chain.pop()
            chain.append(p)
        return chain[:-1]

    return half(points) + half(reversed(points))


def footprint(model, sides=16):
    """Contorno del robot en el suelo, en metros y respecto a base_footprint.

    Es el polígono que lo envuelve por `sides` direcciones: nunca queda por dentro del robot.
    """
    inverse = model.drive.footprint.inverse()
    points = set()
    for link in model.links:
        for leaf in link.leaves:
            size = leaf.shape.BoundBox.DiagonalLength
            for vertex in leaf.shape.tessellate(max(size / 200, 0.05))[0]:
                p = inverse.multVec(vertex)
                points.add((round(p.x / 1000, 4), round(p.y / 1000, 4)))
    hull = _hull(points)
    lines = []
    for k in range(sides):
        a = 2 * math.pi * k / sides
        c, s = math.cos(a), math.sin(a)
        lines.append((c, s, max(x * c + y * s for x, y in hull) + MARGIN))
    corners = []
    for (c1, s1, d1), (c2, s2, d2) in zip(lines, lines[1:] + lines[:1]):
        det = c1 * s2 - s1 * c2
        corners.append((round((d1 * s2 - d2 * s1) / det, 3), round((c1 * d2 - c2 * d1) / det, 3)))
    return _hull(corners)


def _num(value):
    """Nav2 distingue enteros de decimales: siempre con punto."""
    text = f"{value:.4f}".rstrip("0")
    return text + "0" if text.endswith(".") else text


class NavigationSetup:
    """Valores derivados del robot."""

    def __init__(self, model, sensors):
        lidars = [f for f in sensors if f.kind == RobotItems.LIDAR]
        if model.drive is None or not lidars:
            raise RobotError(
                "La navegación necesita ruedas motrices («Tracción diferencial») y un LiDAR 2D "
                "(«Añadir sensor»)."
            )
        item = lidars[0].item
        self.scan = "/" + item.Topic.strip("/ ")
        self.rangeMin = item.MinRange.Value / 1000
        self.rangeMax = item.MaxRange.Value / 1000
        self.polygon = footprint(model)
        self.radius = max(math.hypot(x, y) for x, y in self.polygon)
        self.speed = model.drive.maxLinear
        self.turn = model.drive.maxAngular
        self.acceleration = model.drive.item.MaxLinearAcceleration
        self.turnAcceleration = model.drive.item.MaxAngularAcceleration
        self.resolution = min(0.05, max(0.02, round(self.radius / 5 / 0.005) * 0.005))
        self.inflation = self.radius + 0.15
        self.lookahead = max(0.15, min(0.6, self.radius * 1.5))


def slamYaml(setup):
    return f"""slam_toolbox:
  ros__parameters:
    use_sim_time: true
    mode: mapping
    odom_frame: odom
    map_frame: map
    base_frame: {FOOTPRINT}
    scan_topic: {setup.scan}
    solver_plugin: solver_plugins::CeresSolver
    ceres_linear_solver: SPARSE_NORMAL_CHOLESKY
    ceres_preconditioner: SCHUR_JACOBI
    ceres_trust_strategy: LEVENBERG_MARQUARDT
    ceres_dogleg_type: TRADITIONAL_DOGLEG
    ceres_loss_function: None
    resolution: {_num(setup.resolution)}
    min_laser_range: {_num(setup.rangeMin)}
    max_laser_range: {_num(setup.rangeMax)}
    map_update_interval: 1.0
    transform_publish_period: 0.02
    transform_timeout: 0.2
    tf_buffer_duration: 30.0
    throttle_scans: 1
    minimum_time_interval: 0.2
    minimum_travel_distance: {_num(max(0.05, setup.radius / 2))}
    minimum_travel_heading: 0.15
    use_scan_matching: true
    use_scan_barycenter: true
    do_loop_closing: true
    stack_size_to_use: 40000000
"""


def nav2Yaml(setup):
    n = _num
    polygon = "[" + ", ".join(f"[{n(x)}, {n(y)}]" for x, y in setup.polygon) + "]"
    speed, turn = setup.speed, min(setup.turn, 2.0)
    costmap = f"""      robot_base_frame: {FOOTPRINT}
      resolution: {n(setup.resolution)}
      footprint: "{polygon}"
"""
    layers = f"""      obstacle_layer:
        plugin: nav2_costmap_2d::ObstacleLayer
        enabled: true
        observation_sources: scan
        scan:
          topic: {setup.scan}
          data_type: LaserScan
          marking: true
          clearing: true
          max_obstacle_height: 100.0
          obstacle_min_range: {n(setup.rangeMin)}
          obstacle_max_range: {n(min(setup.rangeMax, 5.0))}
          raytrace_min_range: {n(setup.rangeMin)}
          raytrace_max_range: {n(min(setup.rangeMax, 6.0))}
      inflation_layer:
        plugin: nav2_costmap_2d::InflationLayer
        inflation_radius: {n(setup.inflation)}
        cost_scaling_factor: 8.0
"""
    return f"""# Ajustado al tamaño y las velocidades del robot: radio {setup.radius:.3f} m.
controller_server:
  ros__parameters:
    use_sim_time: true
    enable_stamped_cmd_vel: true
    controller_frequency: 20.0
    min_x_velocity_threshold: 0.001
    min_theta_velocity_threshold: 0.001
    failure_tolerance: 0.3
    progress_checker_plugins: [progress_checker]
    goal_checker_plugins: [general_goal_checker]
    controller_plugins: [FollowPath]
    progress_checker:
      plugin: nav2_controller::PoseProgressChecker
      required_movement_radius: {n(min(0.3, speed * 2))}
      required_movement_angle: 0.3
      movement_time_allowance: 15.0
    general_goal_checker:
      plugin: nav2_controller::SimpleGoalChecker
      stateful: true
      xy_goal_tolerance: {n(max(0.05, setup.resolution * 2))}
      yaw_goal_tolerance: 0.15
    FollowPath:
      plugin: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
      desired_linear_vel: {n(speed * 0.9)}
      lookahead_dist: {n(setup.lookahead)}
      min_lookahead_dist: {n(setup.lookahead * 0.7)}
      max_lookahead_dist: {n(setup.lookahead * 2)}
      lookahead_time: 1.5
      use_velocity_scaled_lookahead_dist: true
      transform_tolerance: 0.2
      min_approach_linear_velocity: {n(min(0.05, speed * 0.3))}
      approach_velocity_scaling_dist: {n(setup.lookahead)}
      use_collision_detection: true
      max_allowed_time_to_collision_up_to_carrot: 1.0
      use_regulated_linear_velocity_scaling: true
      use_cost_regulated_linear_velocity_scaling: false
      regulated_linear_scaling_min_radius: {n(setup.radius * 3)}
      regulated_linear_scaling_min_speed: {n(min(0.1, speed * 0.4))}
      use_rotate_to_heading: true
      rotate_to_heading_min_angle: 0.6
      rotate_to_heading_angular_vel: {n(turn * 0.6)}
      max_angular_accel: {n(setup.turnAcceleration * 0.8)}
      allow_reversing: false

planner_server:
  ros__parameters:
    use_sim_time: true
    expected_planner_frequency: 5.0
    planner_plugins: [GridBased]
    GridBased:
      plugin: nav2_navfn_planner::NavfnPlanner
      tolerance: {n(max(0.1, setup.radius))}
      use_astar: false
      allow_unknown: true

smoother_server:
  ros__parameters:
    use_sim_time: true
    smoother_plugins: [simple_smoother]
    simple_smoother:
      plugin: nav2_smoother::SimpleSmoother
      tolerance: 1.0e-10
      max_its: 1000
      do_refinement: true

behavior_server:
  ros__parameters:
    use_sim_time: true
    enable_stamped_cmd_vel: true
    local_costmap_topic: local_costmap/costmap_raw
    global_costmap_topic: global_costmap/costmap_raw
    local_footprint_topic: local_costmap/published_footprint
    global_footprint_topic: global_costmap/published_footprint
    cycle_frequency: 10.0
    behavior_plugins: [spin, backup, drive_on_heading, wait]
    spin:
      plugin: nav2_behaviors::Spin
    backup:
      plugin: nav2_behaviors::BackUp
    drive_on_heading:
      plugin: nav2_behaviors::DriveOnHeading
    wait:
      plugin: nav2_behaviors::Wait
    local_frame: odom
    global_frame: map
    robot_base_frame: {FOOTPRINT}
    transform_tolerance: 0.2
    simulate_ahead_time: 1.0
    max_rotational_vel: {n(turn * 0.6)}
    min_rotational_vel: {n(min(0.3, turn * 0.2))}
    rotational_acc_lim: {n(setup.turnAcceleration * 0.8)}

bt_navigator:
  ros__parameters:
    use_sim_time: true
    global_frame: map
    robot_base_frame: {FOOTPRINT}
    odom_topic: /odom
    bt_loop_duration: 10
    default_server_timeout: 20
    wait_for_service_timeout: 1000
    navigators: [navigate_to_pose, navigate_through_poses]
    navigate_to_pose:
      plugin: nav2_bt_navigator::NavigateToPoseNavigator
    navigate_through_poses:
      plugin: nav2_bt_navigator::NavigateThroughPosesNavigator

waypoint_follower:
  ros__parameters:
    use_sim_time: true
    loop_rate: 20
    stop_on_failure: false
    waypoint_task_executor_plugin: wait_at_waypoint
    wait_at_waypoint:
      plugin: nav2_waypoint_follower::WaitAtWaypoint
      enabled: true
      waypoint_pause_duration: 200

velocity_smoother:
  ros__parameters:
    use_sim_time: true
    enable_stamped_cmd_vel: true
    smoothing_frequency: 20.0
    scale_velocities: false
    feedback: OPEN_LOOP
    max_velocity: [{n(speed)}, 0.0, {n(turn)}]
    min_velocity: [{n(-speed)}, 0.0, {n(-turn)}]
    max_accel: [{n(setup.acceleration)}, 0.0, {n(setup.turnAcceleration)}]
    max_decel: [{n(-setup.acceleration)}, 0.0, {n(-setup.turnAcceleration)}]
    odom_topic: odom
    odom_duration: 0.1
    deadband_velocity: [0.0, 0.0, 0.0]
    velocity_timeout: 1.0

local_costmap:
  local_costmap:
    ros__parameters:
      use_sim_time: true
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      rolling_window: true
      width: 3
      height: 3
{costmap}      plugins: [obstacle_layer, inflation_layer]
{layers}
global_costmap:
  global_costmap:
    ros__parameters:
      use_sim_time: true
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      track_unknown_space: true
{costmap}      plugins: [static_layer, obstacle_layer, inflation_layer]
      static_layer:
        plugin: nav2_costmap_2d::StaticLayer
        map_subscribe_transient_local: true
{layers}
map_server:
  ros__parameters:
    use_sim_time: true

amcl:
  ros__parameters:
    use_sim_time: true
    base_frame_id: {FOOTPRINT}
    odom_frame_id: odom
    global_frame_id: map
    scan_topic: {setup.scan}
    robot_model_type: nav2_amcl::DifferentialMotionModel
    laser_model_type: likelihood_field
    laser_min_range: {n(setup.rangeMin)}
    laser_max_range: {n(setup.rangeMax)}
    max_beams: 60
    min_particles: 500
    max_particles: 2000
    update_min_d: {n(max(0.05, setup.radius / 2))}
    update_min_a: 0.15
    tf_broadcast: true
    transform_tolerance: 0.5
    # El robot arranca en el origen del mapa. Si no es así, usa «2D Pose Estimate» en RViz.
    set_initial_pose: true
    initial_pose:
      x: 0.0
      y: 0.0
      z: 0.0
      yaw: 0.0
"""


def rviz(setup, sensors):
    def display(kind, name, topic, extra="", durability=None):
        latched = f"        Durability Policy: {durability}\n" if durability else ""
        return f"""    - Class: rviz_default_plugins/{kind}
      Enabled: true
      Name: {name}
      Topic:
        Value: {topic}
{latched}{extra}"""

    extra = display("Map", "Mapa", "/map", durability="Transient Local")
    extra += display(
        "Map",
        "Obstaculos",
        "/local_costmap/costmap",
        "      Alpha: 0.5\n      Color Scheme: costmap\n",
        "Transient Local",
    )
    extra += display("Path", "Ruta", "/plan", "      Color: 0; 120; 255\n      Line Width: 0.02\n")
    extra += display("Polygon", "Huella", "/local_costmap/published_footprint")
    tools = """    - Class: rviz_default_plugins/SetInitialPose
      Topic:
        Value: /initialpose
    - Class: rviz_default_plugins/SetGoal
      Topic:
        Value: /goal_pose
"""
    return SimulationFiles.rviz("map", sensors, extra, tools, distance=6)


def launch(package, world):
    return f'''"""Navegación autónoma en Gazebo.

Sin `map`, el robot hace el mapa mientras se mueve (slam_toolbox). Con `map:=<archivo.yaml>` se
localiza en uno guardado (AMCL). En RViz, «2D Goal Pose» lo envía a un punto.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory("{package}")
    slam = get_package_share_directory("slam_toolbox")
    config = os.path.join(share, "config", "nav2.yaml")
    savedMap = LaunchConfiguration("map")
    mapping = IfCondition(PythonExpression(["'", savedMap, "' == ''"]))
    localizing = IfCondition(PythonExpression(["'", savedMap, "' != ''"]))

    def server(package, executable, remappings=()):
        return Node(
            package=package,
            executable=executable,
            name=executable,
            output="screen",
            parameters=[config],
            remappings=list(remappings),
        )

    def manager(name, nodes):
        return Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name=name,
            output="screen",
            parameters=[{{"use_sim_time": True, "autostart": True, "node_names": nodes}}],
        )

    # Las órdenes pasan por velocity_smoother antes de llegar a las ruedas.
    raw = [("cmd_vel", "cmd_vel_nav")]
    smoothed = [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")]

    return LaunchDescription([
        DeclareLaunchArgument("map", default_value="", description="Mapa guardado (.yaml)"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "world",
            default_value="{world}",
            description="Nombre de un mundo de worlds/ o ruta de un archivo .sdf",
        ),
        GroupAction([
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, "launch", "gazebo.launch.py")),
                launch_arguments={{
                    "world": LaunchConfiguration("world"),
                    "rviz": "false",
                }}.items(),
            ),
        ]),
        GroupAction(condition=mapping, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(slam, "launch", "online_async_launch.py")
                ),
                launch_arguments={{
                    "use_sim_time": "true",
                    "slam_params_file": os.path.join(share, "config", "slam.yaml"),
                }}.items(),
            ),
        ]),
        GroupAction(condition=localizing, actions=[
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[config, {{"yaml_filename": savedMap}}],
            ),
            server("nav2_amcl", "amcl"),
            manager("lifecycle_manager_localization", ["map_server", "amcl"]),
        ]),
        server("nav2_controller", "controller_server", raw),
        server("nav2_smoother", "smoother_server"),
        server("nav2_planner", "planner_server"),
        server("nav2_behaviors", "behavior_server", raw),
        server("nav2_bt_navigator", "bt_navigator"),
        server("nav2_waypoint_follower", "waypoint_follower"),
        server("nav2_velocity_smoother", "velocity_smoother", smoothed),
        manager("lifecycle_manager_navigation", [
            "controller_server",
            "smoother_server",
            "planner_server",
            "behavior_server",
            "velocity_smoother",
            "bt_navigator",
            "waypoint_follower",
        ]),
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", os.path.join(share, "rviz", "navigation.rviz")],
            parameters=[{{"use_sim_time": True}}],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
'''


DEPENDS = [
    "nav2_amcl", "nav2_behaviors", "nav2_bt_navigator", "nav2_controller",
    "nav2_lifecycle_manager", "nav2_map_server", "nav2_navfn_planner", "nav2_planner",
    "nav2_regulated_pure_pursuit_controller", "nav2_smoother", "nav2_velocity_smoother",
    "nav2_waypoint_follower", "slam_toolbox",
]  # fmt: skip
