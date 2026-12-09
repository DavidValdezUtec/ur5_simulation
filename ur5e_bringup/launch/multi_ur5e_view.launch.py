"""
Visualizacion pura de los robots UR definidos en config/config.json (sin
Gazebo, sin ros2_control y sin conectarse al hardware real).

Por cada robot lanza en su namespace (/<name>):
  - robot_state_publisher      (publica /<name>/robot_description y /tf)
  - joint_state_publisher_gui  (sliders para mover cada articulacion en
                                /<name>/joint_states; o joint_state_publisher
                                sin GUI si jsp_gui:=false)

Ademas abre una instancia de RViz2 preconfigurada con Fixed Frame 'world' y un
display RobotModel por cada robot activo (salvo que rviz:=false).

Uso:
  ros2 launch ur5e_bringup multi_ur5e_view.launch.py
  ros2 launch ur5e_bringup multi_ur5e_view.launch.py robot:=r1
  ros2 launch ur5e_bringup multi_ur5e_view.launch.py robot:=r1 show_tf:=true
  ros2 launch ur5e_bringup multi_ur5e_view.launch.py jsp_gui:=false
"""

import os
import tempfile

import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, PushRosNamespace

from ur5e_bringup.launch_utils import (
    base_xacro_args,
    declare_config_argument,
    load_robots,
    robot_description,
)


def _render_rviz_config(robots, show_tf=False):
    """Genera un archivo .rviz temporal adaptado a los robots activos."""
    displays = [
        {
            "Alpha": 0.5,
            "Cell Size": 0.5,
            "Class": "rviz_default_plugins/Grid",
            "Color": "160; 160; 164",
            "Enabled": True,
            "Line Style": {"Line Width": 0.03, "Value": "Lines"},
            "Name": "Grid",
            "Normal Cell Count": 0,
            "Offset": {"X": 0, "Y": 0, "Z": 0},
            "Plane": "XY",
            "Plane Cell Count": 12,
            "Reference Frame": "<Fixed Frame>",
            "Value": True,
        },
        {
            "Class": "rviz_default_plugins/TF",
            "Enabled": show_tf,
            "Frame Timeout": 15,
            "Frames": {"All Enabled": True},
            "Marker Scale": 0.3,
            "Name": "TF",
            "Show Arrows": True,
            "Show Axes": True,
            "Show Names": True,
            "Update Interval": 0,
            "Value": show_tf,
        },
    ]

    for robot in robots:
        name = robot["name"]
        displays.append(
            {
                "Alpha": 1,
                "Class": "rviz_default_plugins/RobotModel",
                "Collision Enabled": False,
                "Description File": "",
                "Description Source": "Topic",
                "Description Topic": {
                    "Depth": 5,
                    "Durability Policy": "Transient Local",
                    "History Policy": "Keep Last",
                    "Reliability Policy": "Reliable",
                    "Value": f"/{name}/robot_description",
                },
                "Enabled": True,
                "Name": f"RobotModel ({name})",
                "TF Prefix": "",
                "Update Interval": 0,
                "Value": True,
                "Visual Enabled": True,
            }
        )

    rviz_data = {
        "Panels": [
            {"Class": "rviz_common/Displays", "Name": "Displays"},
            {"Class": "rviz_common/Selection", "Name": "Selection"},
            {"Class": "rviz_common/Tool Properties", "Name": "Tool Properties"},
            {"Class": "rviz_common/Views", "Name": "Views"},
        ],
        "Visualization Manager": {
            "Class": "",
            "Displays": displays,
            "Enabled": True,
            "Global Options": {
                "Background Color": "48; 48; 48",
                "Fixed Frame": "world",
                "Frame Rate": 30,
            },
            "Name": "root",
            "Tools": [
                {"Class": "rviz_default_plugins/Interact", "Hide Inactive Objects": True},
                {"Class": "rviz_default_plugins/MoveCamera"},
                {"Class": "rviz_default_plugins/Select"},
                {"Class": "rviz_default_plugins/FocusCamera"},
                {"Class": "rviz_default_plugins/Measure", "Line color": "128; 128; 0"},
            ],
            "Transformation": {"Current": {"Class": "rviz_default_plugins/TF"}},
            "Value": True,
            "Views": {
                "Current": {
                    "Class": "rviz_default_plugins/Orbit",
                    "Distance": 3.0,
                    "Focal Point": {"X": 0.0, "Y": 0.0, "Z": 0.4},
                    "Focal Shape Fixed Size": True,
                    "Focal Shape Size": 0.05,
                    "Invert Z Axis": False,
                    "Name": "Current View",
                    "Near Clip Distance": 0.01,
                    "Pitch": 0.35,
                    "Target Frame": "<Fixed Frame>",
                    "Value": "Orbit (rviz)",
                    "Yaw": 0.6,
                },
                "Saved": None,
            },
        },
    }

    out_dir = os.path.join(tempfile.gettempdir(), "ur5e_bringup")
    os.makedirs(out_dir, exist_ok=True)
    out_path = os.path.join(out_dir, "multi_ur5e_view.rviz")
    with open(out_path, "w") as f:
        yaml.safe_dump(rviz_data, f, sort_keys=False)
    return out_path


def _robot_group(robot, use_gui):
    xacro_args = base_xacro_args(robot)
    name = xacro_args["name"]

    description = robot_description({
        **xacro_args,
        "use_fake_hardware": "true",
        "sim_ignition": "false",
    })

    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[description],
    )

    if use_gui:
        joint_state_publisher_node = Node(
            package="joint_state_publisher_gui",
            executable="joint_state_publisher_gui",
            name=f"joint_state_publisher_gui_{name}",
            output="screen",
        )
    else:
        joint_state_publisher_node = Node(
            package="joint_state_publisher",
            executable="joint_state_publisher",
            name=f"joint_state_publisher_{name}",
            output="screen",
        )

    return GroupAction([
        PushRosNamespace(name),
        robot_state_publisher_node,
        joint_state_publisher_node,
    ])


def _launch_setup(context, *args, **kwargs):
    robots = load_robots(LaunchConfiguration("config").perform(context))
    robot_filter = LaunchConfiguration("robot").perform(context).strip()
    if robot_filter:
        available = [r["name"] for r in robots]
        robots = [r for r in robots if r["name"] == robot_filter]
        if not robots:
            raise RuntimeError(
                f"El robot '{robot_filter}' no existe en config.json. "
                f"Disponibles: {available}"
            )

    use_gui = LaunchConfiguration("jsp_gui").perform(context).lower() == "true"
    launch_rviz = LaunchConfiguration("rviz").perform(context).lower() == "true"
    rviz_config = LaunchConfiguration("rviz_config").perform(context).strip()
    show_tf = LaunchConfiguration("show_tf").perform(context).lower() == "true"

    actions = [_robot_group(robot, use_gui) for robot in robots]

    if launch_rviz:
        if not rviz_config:
            rviz_config = _render_rviz_config(robots, show_tf=show_tf)
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                output="log",
                arguments=["-d", rviz_config],
            )
        )

    return actions


def generate_launch_description():
    declared_arguments = [
        declare_config_argument(),
        DeclareLaunchArgument(
            "robot",
            default_value="",
            description="Nombre de un robot especifico de config.json a visualizar (ej. 'r1'). Vacio = todos.",
        ),
        DeclareLaunchArgument(
            "jsp_gui",
            default_value="true",
            description="Abrir joint_state_publisher_gui para mover las articulaciones con sliders.",
        ),
        DeclareLaunchArgument(
            "rviz",
            default_value="true",
            description="Abrir RViz2 preconfigurado con los robots de la celda.",
        ),
        DeclareLaunchArgument(
            "rviz_config",
            default_value="",
            description="Ruta opcional a un archivo .rviz personalizado (vacio = autogenerado).",
        ),
        DeclareLaunchArgument(
            "show_tf",
            default_value="false",
            description="Activar por defecto la visualizacion de frames TF en RViz2.",
        ),
    ]

    return LaunchDescription(declared_arguments + [OpaqueFunction(function=_launch_setup)])
