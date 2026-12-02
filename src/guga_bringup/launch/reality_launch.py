import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("guga_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    world = LaunchConfiguration("world")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    rviz_config_file = LaunchConfiguration("rviz_config_file")
    use_robot_state_pub = LaunchConfiguration("use_robot_state_pub")
    use_rviz = LaunchConfiguration("use_rviz")
    use_communication = LaunchConfiguration("use_communication")
    use_sentry_comm = LaunchConfiguration("use_sentry_comm")
    use_decision = LaunchConfiguration("use_decision")
    use_semantic_map = LaunchConfiguration("use_semantic_map")
    tunnel_yaml = LaunchConfiguration("tunnel_yaml")
    show_prior_pcd = LaunchConfiguration("show_prior_pcd")
    pcd_save = LaunchConfiguration("pcd_save")
    pcd_save_path = LaunchConfiguration("pcd_save_path")
    pcd_save_require_lost = LaunchConfiguration("pcd_save_require_lost")
    pcd_save_trigger_topic = LaunchConfiguration("pcd_save_trigger_topic")
    # ── 参数分层（与 simulation 同机制）：planner/controller 选择 → 三文件合并 ──
    planner = LaunchConfiguration("planner")
    controller = LaunchConfiguration("controller")
    terrain_backend = LaunchConfiguration("terrain_backend")
    base_params_file = LaunchConfiguration("base_params_file")
    controller_params_file = LaunchConfiguration("controller_params_file")
    planner_params_file = LaunchConfiguration("planner_params_file")

    # Declare the launch arguments
    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace",
        default_value="",
        description="Top-level namespace",
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam",
        default_value="False",
        description="Whether run a SLAM. If True, it will disable small_gicp and send static tf (map->odom)",
    )

    declare_world_cmd = DeclareLaunchArgument(
        "world",
        default_value="floor2",
        description="Select world: 'floor2' (map file share the same name as the this parameter)",
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "map", "reality", "")),
            world,
            TextSubstitution(text=".yaml"),
        ],
        description="Full path to map file to load",
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description="Full path to prior pcd file to load",
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="False",
        description="Use simulation (Gazebo) clock if True",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        # 单文件覆盖模式当前**未启用**：reality_launch 与 bringup_launch 都把
        # params_file 置空以强制三文件合并（base → controller → planner），见
        # 670049b。该参数仅为兼容保留，传值不会生效；默认值指向 base.yaml，
        # 避免默认值指向不存在的文件。
        default_value=os.path.join(bringup_dir, "config", "reality", "base.yaml"),
        description=(
            "Reserved: single params file override is currently disabled "
            "(params_file is forced empty; 3-file merge always applies)"
        ),
    )
    declare_planner_cmd = DeclareLaunchArgument(
        "planner", default_value="smac2d", choices=["jps", "smac2d"],
        description="Global planner: jps or smac2d (config/reality/planner/)",
    )
    declare_controller_cmd = DeclareLaunchArgument(
        "controller", default_value="mppi", choices=["pid", "mppi"],
        description="Controller: pid or mppi (config/reality/controller/)",
    )
    declare_terrain_backend_cmd = DeclareLaunchArgument(
        "terrain_backend", default_value="terrain_analysis",
        choices=["terrain_analysis", "groundgrid"],
        description="Terrain segmentation backend: terrain_analysis or groundgrid",
    )

    def reality_params_file(which):
        return os.path.join(bringup_dir, "config", "reality", which)

    # 单文件覆盖模式未启用（见 declare_params_file_cmd 的说明），三文件合并固定生效：
    # base 固定，controller/planner 两层的文件由 controller:=/planner:= 决定，
    # 否则选了 pid/jps 却仍然加载 mppi/smac2d 的参数。
    params_file = ""
    declare_base_params_file_cmd = DeclareLaunchArgument(
        "base_params_file", default_value=reality_params_file("base.yaml"),
        description="Common params file (merge base layer)",
    )
    declare_controller_params_file_cmd = DeclareLaunchArgument(
        "controller_params_file",
        default_value=PythonExpression(
            [
                "'", controller, "' == 'mppi' and '",
                reality_params_file("controller/mppi.yaml"),
                "' or '", reality_params_file("controller/pid.yaml"), "'",
            ]
        ),
        description="Controller-diff params file, chosen by controller:= (mppi|pid)",
    )
    declare_planner_params_file_cmd = DeclareLaunchArgument(
        "planner_params_file",
        default_value=PythonExpression(
            [
                "'", planner, "' == 'jps' and '",
                reality_params_file("planner/jps.yaml"),
                "' or '", reality_params_file("planner/smac2d.yaml"), "'",
            ]
        ),
        description="Planner-diff params file, chosen by planner:= (jps|smac2d)",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_use_robot_state_pub_cmd = DeclareLaunchArgument(
        "use_robot_state_pub",
        # default_value="False", # disable robot_state_publisher when using reality
        default_value="True",
        description="Whether to start the robot state publisher",
    )

    declare_rviz_config_file_cmd = DeclareLaunchArgument(
        "rviz_config_file",
        default_value=os.path.join(bringup_dir, "rviz", "nav2_default_view.rviz"),
        description="Full path to the RVIZ config file to use",
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        "use_rviz", default_value="True", description="Whether to start RVIZ"
        # "use_rviz", default_value="False", description="Whether to start RVIZ"
    )

    declare_use_communication_cmd = DeclareLaunchArgument(
        "use_communication",
        default_value="True",
        description="Whether to start the communication node",
    )

    declare_use_sentry_comm_cmd = DeclareLaunchArgument(
        "use_sentry_comm",
        default_value="True",
        description="True 时用 sentry_comm 的节点替代旧 serial_driver",
    )

    declare_use_decision_cmd = DeclareLaunchArgument(
        "use_decision",
        default_value="False",
        description="Whether to start simple_decision",
    )

    declare_use_semantic_map_cmd = DeclareLaunchArgument(
        "use_semantic_map",
        default_value="False",
        description="是否启动语义地图节点；没有对应语义文件时自动跳过",
    )

    declare_tunnel_yaml_cmd = DeclareLaunchArgument(
        "tunnel_yaml",
        default_value=PythonExpression([
            "'",
            map_yaml_file,
            "'.replace('.yaml', '_semantic_map.yaml')",
        ]),
        description="语义地图文件路径；缺省由 map 参数推导（<地图去后缀>_semantic_map.yaml）",
    )

    declare_show_prior_pcd_cmd = DeclareLaunchArgument(
        "show_prior_pcd",
        default_value="True",
        description="Publish the prior PCD in navigation; forced off in mapping mode",
    )

    declare_pcd_save_cmd = DeclareLaunchArgument(
        "pcd_save",
        default_value="",
        description=(
            "Override point_lio pcd_save.pcd_save_en when non-empty (True/False); "
            "empty uses the value in base.yaml"
        ),
    )

    declare_pcd_save_path_cmd = DeclareLaunchArgument(
        "pcd_save_path",
        default_value=[
            TextSubstitution(text=os.path.join(bringup_dir, "pcd", "reality", "")),
            world,
            TextSubstitution(text=".pcd"),
        ],
        description=(
            "Navigation-mode PCD output path; defaults to the prior map path "
            "pcd/reality/<world>.pcd and overwrites it on shutdown"
        ),
    )

    declare_pcd_save_trigger_topic_cmd = DeclareLaunchArgument(
        "pcd_save_trigger_topic",
        default_value="gicp_lost",
        description=(
            "Bool topic used when pcd_save_require_lost is True; saving starts "
            "after it receives true"
        ),
    )

    declare_pcd_save_require_lost_cmd = DeclareLaunchArgument(
        "pcd_save_require_lost",
        default_value="True",
        description=(
            "Wait for the GICP LOST trigger before saving navigation PCD; "
            "False saves from startup"
        ),
    )

    # Create our own temporary YAML files that include substitutions

    # livox 节点参数直接指向 base.yaml 的绝对路径,不经过 PythonExpression
    # 动态求值(base_params_file 在 bringup 层才被 ReplaceString 处理,此处
    # 求值为空会触发 RewrittenYaml 打开 '' → FileNotFoundError)。
    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=os.path.join(bringup_dir, "config", "reality", "base.yaml"),
            root_key=namespace,
            param_rewrites={"use_sim_time": use_sim_time},
            convert_types=True,
        ),
        allow_substs=True,
    )

    start_robot_state_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "support", "robot_state_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(use_robot_state_pub),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    # When not using robot state publisher, start static TF publisher
    start_static_tf_publisher_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "support", "static_tf_publisher_launch.py")
        ),
        # NOTE: This startup file is only used when the navigation module is standalone
        condition=IfCondition(PythonExpression(["not ", use_robot_state_pub])),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
        }.items(),
    )

    start_livox_ros_driver2_node = Node(
        package="livox_ros_driver2",
        executable="livox_ros_driver2_node",
        name="livox_ros_driver2",
        output="screen",
        namespace=namespace,
        parameters=[configured_params],
    )

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "support", "rviz_launch.py")
        ),
        condition=IfCondition(use_rviz),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "rviz_config": rviz_config_file,
        }.items(),
    )

    bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "core", "bringup_launch.py")
        ),
        launch_arguments={
            "namespace": namespace,
            "slam": slam,
            "map": map_yaml_file,
            "prior_pcd_file": prior_pcd_file,
            "show_prior_pcd": show_prior_pcd,
            "pcd_save": pcd_save,
            "pcd_save_path": pcd_save_path,
            "pcd_save_require_lost": pcd_save_require_lost,
            "pcd_save_trigger_topic": pcd_save_trigger_topic,
            "use_sim_time": use_sim_time,
            "controller": controller,
            "planner": planner,
            "terrain_backend": terrain_backend,
            "params_file": params_file,
            "base_params_file": base_params_file,
            "controller_params_file": controller_params_file,
            "planner_params_file": planner_params_file,
            "autostart": autostart,
            "use_composition": use_composition,
            "use_respawn": use_respawn,
        }.items(),
    )

    communication_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, "support", "communication_launch.py")
        ),
        condition=IfCondition(use_communication),
        launch_arguments={
            "namespace": namespace,
            "use_sim_time": use_sim_time,
            "use_sentry_comm": use_sentry_comm,
            "params_file": base_params_file,
        }.items(),
    )

    decision_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("simple_decision"),
                "launch",
                "simple_decision.launch.py",
            )
        ),
        condition=IfCondition(use_decision),
        launch_arguments={"namespace": namespace}.items(),
    )

    semantic_map_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("guga_decision_common"),
                "launch",
                "semantic_map.launch.py",
            )
        ),
        condition=IfCondition(use_semantic_map),
        launch_arguments={"tunnel_yaml": tunnel_yaml, "namespace": namespace}.items(),
    )

    ld = LaunchDescription()

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_world_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_planner_cmd)
    ld.add_action(declare_controller_cmd)
    ld.add_action(declare_terrain_backend_cmd)
    ld.add_action(declare_base_params_file_cmd)
    ld.add_action(declare_controller_params_file_cmd)
    ld.add_action(declare_planner_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_rviz_config_file_cmd)
    ld.add_action(declare_use_robot_state_pub_cmd)
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(declare_use_communication_cmd)
    ld.add_action(declare_use_sentry_comm_cmd)
    ld.add_action(declare_use_decision_cmd)
    ld.add_action(declare_use_semantic_map_cmd)
    ld.add_action(declare_tunnel_yaml_cmd)
    ld.add_action(declare_show_prior_pcd_cmd)
    ld.add_action(declare_pcd_save_cmd)
    ld.add_action(declare_pcd_save_path_cmd)
    ld.add_action(declare_pcd_save_trigger_topic_cmd)
    ld.add_action(declare_pcd_save_require_lost_cmd)
    ld.add_action(declare_use_respawn_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(start_robot_state_publisher_cmd)
    ld.add_action(start_static_tf_publisher_cmd)
    ld.add_action(start_livox_ros_driver2_node)
    ld.add_action(bringup_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(communication_cmd)
    ld.add_action(decision_cmd)
    ld.add_action(semantic_map_cmd)

    return ld
