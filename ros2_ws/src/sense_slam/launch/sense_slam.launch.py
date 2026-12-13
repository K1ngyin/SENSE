import os
import sqlite3
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    SetLaunchConfiguration,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def _include(package, launch_file, launch_arguments=None, *, condition=None):
    path = os.path.join(
        get_package_share_directory(package), "launch", launch_file
    )
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path),
        launch_arguments=(launch_arguments or {}).items(),
        condition=condition,
    )


def _find_project_root(package_share):
    configured_root = os.environ.get("SENSE_PROJECT_ROOT")
    if configured_root:
        return Path(configured_root).expanduser()

    share_path = Path(package_share)
    for candidate in (share_path, *share_path.parents):
        if (candidate / "ros2_ws").is_dir():
            return candidate

    # Fallback for the standard deployment path when the package was installed
    # outside the project workspace.
    return Path.home() / "project" / "SENSE"


def _launch_odometry(context, ekf_config, visual_config, visual_odometry):
    enabled = IfCondition(visual_odometry).evaluate(context)
    nodes = [
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            output="screen",
            parameters=[ekf_config, visual_config] if enabled else [ekf_config],
            remappings=[("odometry/filtered", "/odometry/filtered")],
        )
    ]
    if enabled:
        nodes.extend(
            [
                Node(
                    package="rtabmap_odom",
                    executable="rgbd_odometry",
                    name="rgbd_odometry",
                    output="screen",
                    parameters=[visual_config],
                    remappings=[
                        ("rgb/image", "/camera/color/image_raw"),
                        ("depth/image", "/camera/depth/image_raw"),
                        ("rgb/camera_info", "/camera/color/camera_info"),
                        ("odom", "/visual/odom"),
                        ("odom_info", "/rgbd_odometry/odom_info"),
                    ],
                ),
                Node(
                    package="sense_slam",
                    executable="visual_odom_gate",
                    name="visual_odom_gate",
                    output="screen",
                    parameters=[visual_config],
                ),
            ]
        )
    return nodes


def _prepare_navigation(context):
    # Validate before opening any hardware, so a typo cannot create an empty map.
    path = Path(LaunchConfiguration("database_path").perform(context)).expanduser().resolve()
    if not path.is_file():
        raise RuntimeError(f"Navigation requires database_path:=/path/to/map.db (missing {path})")
    try:
        db = sqlite3.connect(path.as_uri() + "?mode=ro", uri=True)
        try:
            if not db.execute("SELECT 1 FROM Feature LIMIT 1").fetchone():
                raise RuntimeError("Map has no visual features. Remap with loop_closure:=true.")
            if not db.execute(
                "SELECT 1 FROM Data WHERE cell_size > 0 AND "
                "(ground_cells IS NOT NULL OR obstacle_cells IS NOT NULL "
                "OR empty_cells IS NOT NULL) LIMIT 1"
            ).fetchone():
                raise RuntimeError("Navigation requires a map with occupancy grid data.")
        finally:
            db.close()
    except sqlite3.Error as exc:
        raise RuntimeError(f"Cannot read RTAB-Map database {path}: {exc}") from exc
    return [
        SetLaunchConfiguration("database_path", str(path)),
        SetLaunchConfiguration("localization", "true"),
    ]


def _launch_rtabmap(context, database_path, localization, loop_closure):
    localizing = IfCondition(localization).evaluate(context)
    closing_loops = IfCondition(loop_closure).evaluate(context)
    rtabmap_publishes_tf = localizing or closing_loops
    parameters = {
        "frame_id": "base_link",
        "map_frame_id": "map",
        # RTAB-Map looks up the main EKF pose in TF at the image timestamp.
        "odom_frame_id": "odom",
        "publish_tf": rtabmap_publishes_tf,
        "subscribe_rgb": True,
        "subscribe_depth": True,
        "subscribe_rgbd": False,
        "subscribe_odom": True,
        "approx_sync": True,
        "approx_sync_max_interval": 0.02,
        "sync_queue_size": 30,
        "qos": 2,
        "qos_camera_info": 2,
        "wait_for_transform": 0.2,
        "database_path": database_path,
        "Mem/IncrementalMemory": "false" if localizing else "true",
        "Mem/InitWMWithAllNodes": "true",
        "Grid/Sensor": "1",
        "Grid/3D": "false",
        "Grid/CellSize": "0.05",
        "Grid/RangeMax": "4.0",
        "Rtabmap/DetectionRate": "1.0",
    }
    if IfCondition(LaunchConfiguration("navigation")).evaluate(context):
        parameters.update({
            "Mem/LocalizationReadOnly": "true",
            # Mapping disables this in the saved database. During localization,
            # also compare nearby keyframes around an RViz initial pose.
            "RGBD/ProximityBySpace": "true",
            "Reg/Force3DoF": "true",
            "RGBD/LinearUpdate": "0.0",
            "RGBD/AngularUpdate": "0.0",
            "pub_loc_pose_only_when_localizing": True,
            "latch": True,
        })
    if not localizing:
        parameters.update({
            "Kp/MaxFeatures": "500" if closing_loops else "-1",
            "Optimizer/Iterations": "20" if closing_loops else "0",
            "Reg/Force3DoF": "true",
            # Integrate free-space observations even while the robot is stopped.
            "RGBD/LinearUpdate": "0.0",
            "RGBD/AngularUpdate": "0.0",
            "Grid/RayTracing": "true",
            # Limit the number of clear observations needed after repeated hits.
            "GridGlobal/ProbMiss": "0.35",
            "GridGlobal/ProbClampingMax": "0.90",
            "RGBD/NeighborLinkRefining": "false",
            "RGBD/ProximityBySpace": "false",
            "RGBD/ProximityByTime": "false",
        })

    rtabmap = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        name="rtabmap",
        output="screen",
        parameters=[parameters],
        remappings=[
            ("rgb/image", "/camera/color/image_raw"),
            ("depth/image", "/camera/depth/image_raw"),
            ("rgb/camera_info", "/camera/color/camera_info"),
            ("odom", "/odometry/filtered"),
        ],
    )
    if rtabmap_publishes_tf:
        return [rtabmap]

    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom",
        arguments=["--frame-id", "map", "--child-frame-id", "odom"],
    )
    return [map_to_odom, rtabmap]


def generate_launch_description():
    slam_share = get_package_share_directory("sense_slam")
    project_root = _find_project_root(slam_share)
    maps_dir = project_root / "save" / "maps"
    maps_dir.mkdir(parents=True, exist_ok=True)
    timestamp = os.environ.get("SENSE_SLAM_RUN_ID") or datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    run_dir = maps_dir / timestamp
    logs_dir = run_dir / "logs"
    logs_dir.mkdir(parents=True, exist_ok=True)
    default_database_path = run_dir / f"sense_slam_{timestamp}.db"
    chassis_share = get_package_share_directory("chassis_driver")
    ekf_config = os.path.join(chassis_share, "config", "ekf.yaml")

    visual_config = os.path.join(slam_share, "config", "visual_odometry.yaml")
    visual_odometry = LaunchConfiguration("visual_odometry")
    semantic_map = LaunchConfiguration("semantic_map")
    semantic_rate = LaunchConfiguration("semantic_inference_hz")
    replay = LaunchConfiguration("replay")
    live_only = UnlessCondition(replay)
    navigation = IfCondition(LaunchConfiguration("navigation"))

    camera_params = LaunchConfiguration("camera_params_file")
    chassis_port = LaunchConfiguration("port")
    odom_yaw_source = LaunchConfiguration("odom_yaw_source")
    database_path = LaunchConfiguration("database_path")
    localization = LaunchConfiguration("localization")
    loop_closure = LaunchConfiguration("loop_closure")
    camera_x = LaunchConfiguration("camera_x")
    camera_y = LaunchConfiguration("camera_y")
    camera_z = LaunchConfiguration("camera_z")
    camera_roll = LaunchConfiguration("camera_roll")
    camera_pitch = LaunchConfiguration("camera_pitch")
    camera_yaw = LaunchConfiguration("camera_yaw")

    robot_description = _include(
        "robot_description",
        "robot_description.launch.py",
        {
            "camera_x": camera_x,
            "camera_y": camera_y,
            "camera_z": camera_z,
            "camera_roll": camera_roll,
            "camera_pitch": camera_pitch,
            "camera_yaw": camera_yaw,
            "use_rviz": "false",
        },
    )
    # RViz needs the robot model in replay, but only the bag owns the sensor TF.
    robot_description = GroupAction(actions=[
        SetRemap(src="/tf_static", dst="/sense/replay/model_tf_static",
                 condition=IfCondition(replay)),
        robot_description,
    ])
    camera_driver = _include(
        "astra_camera_driver",
        "astra_camera.launch.py",
        {
            "params_file": camera_params,
            "use_rviz": "false",
            "publish_robot_description": "false",
        },
        condition=live_only,
    )
    chassis_driver = _include(
        "chassis_driver",
        "chassis_driver.launch.py",
        {
            "port": chassis_port,
            "odom_topic": "/wheel/odom",
            "odom_yaw_source": odom_yaw_source,
            "cmd_vel_topic": LaunchConfiguration("chassis_cmd_vel_topic"),
            "feedback_only": LaunchConfiguration("chassis_feedback_only"),
        },
        condition=live_only,
    )

    imu_trail_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="wheel_imu_test_ekf",
        namespace="chassis_test",
        output="screen",
        parameters=[ekf_config, {"publish_tf": False}],
        remappings=[("odometry/filtered", "imu_odom")],
    )

    return LaunchDescription(
        [
            SetEnvironmentVariable("ROS_LOG_DIR", str(logs_dir)),
            DeclareLaunchArgument(
                "port",
                default_value="auto",
                description=(
                    "Chassis serial port; auto selects a unique serial device"
                ),
            ),
            DeclareLaunchArgument(
                "odom_yaw_source",
                default_value="imu",
                choices=["imu", "wheel"],
                description="Yaw source for the orange chassis odometry trail.",
            ),
            DeclareLaunchArgument(
                "camera_params_file",
                default_value=os.path.join(
                    get_package_share_directory("astra_camera_driver"),
                    "config",
                    "astra_camera.yaml",
                ),
                description="Astra camera parameters and calibration",
            ),
            DeclareLaunchArgument(
                "database_path",
                default_value=str(default_database_path),
                description=(
                    "RTAB-Map database path; defaults to a timestamped database "
                    "under the project save/maps directory"
                ),
            ),
            DeclareLaunchArgument(
                "localization",
                default_value="false",
                description=(
                    "Use visual localization against an existing RTAB-Map database"
                ),
            ),
            DeclareLaunchArgument(
                "loop_closure",
                default_value="true",
                description="Enable visual loop closure and pose-graph optimization during mapping",
            ),
            DeclareLaunchArgument("chassis_cmd_vel_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("chassis_feedback_only", default_value="false", choices=["true", "false"]),
            DeclareLaunchArgument("navigation_output_topic", default_value="/cmd_vel"),
            DeclareLaunchArgument("camera_x", default_value="0.0"),
            DeclareLaunchArgument("camera_y", default_value="0.0"),
            DeclareLaunchArgument("camera_z", default_value="0.10"),
            DeclareLaunchArgument("camera_roll", default_value="0.0"),
            DeclareLaunchArgument("camera_pitch", default_value="0.0"),
            DeclareLaunchArgument("camera_yaw", default_value="0.0"),
            DeclareLaunchArgument(
                "visual_odometry",
                default_value="true",
                description="Fuse quality-gated RGB-D odometry velocities in the SLAM EKF",
            ),
            DeclareLaunchArgument(
                "replay",
                default_value="false",
                description="Use bag time and recorded static TF instead of live drivers",
            ),
            DeclareLaunchArgument(
                "semantic_map",
                default_value="false",
                description="Run RK3588 YOLOv8n RGB-D semantic mapping alongside SLAM",
            ),
            DeclareLaunchArgument(
                "semantic_inference_hz",
                default_value="8.0",
                description="Maximum semantic inference rate in Hz",
            ),
            DeclareLaunchArgument(
                "navigation", default_value="false",
                description="Localize in database_path and enable RViz goals with Nav2",
            ),
            DeclareLaunchArgument(
                "nav_rviz", default_value="false",
                description="Open the navigation RViz view on this machine",
            ),
            OpaqueFunction(function=_prepare_navigation, condition=navigation),
            SetParameter(name="use_sim_time", value=True, condition=IfCondition(replay)),
            robot_description,
            camera_driver,
            chassis_driver,
            OpaqueFunction(
                function=_launch_odometry, args=[ekf_config, visual_config, visual_odometry]
            ),
            imu_trail_ekf,
            Node(
                package="sense_slam",
                executable="replay_static_tf",
                condition=IfCondition(replay),
            ),
            OpaqueFunction(
                function=_launch_rtabmap, args=[database_path, localization, loop_closure]
            ),
            Node(
                package="sense_slam",
                executable="saved_semantic_markers",
                condition=navigation,
                output="screen",
                parameters=[{"database_path": ParameterValue(database_path, value_type=str)}],
            ),
            _include(
                "sense_slam", "navigation.launch.py",
                {
                    "replay": replay,
                    "nav_rviz": LaunchConfiguration("nav_rviz"),
                    "navigation_output_topic": LaunchConfiguration("navigation_output_topic"),
                },
                condition=navigation,
            ),
            Node(
                package="sense_slam",
                executable="semantic_map",
                additional_env={"SENSE_PROJECT_ROOT": str(project_root)},
                name="semantic_map",
                output="screen",
                condition=IfCondition(semantic_map),
                parameters=[{
                    "inference_hz": ParameterValue(semantic_rate, value_type=float),
                    "output_path": str(run_dir / "semantic_map.json"),
                    "map_version": timestamp,
                    "slam_database": ParameterValue(database_path, value_type=str),
                }],
            ),
        ]
    )
