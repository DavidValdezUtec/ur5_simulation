from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    servo = LaunchConfiguration("servo")
    button_topic = LaunchConfiguration("button_topic")
    servo_topic = LaunchConfiguration("servo_topic")
    open_angle = LaunchConfiguration("open_angle")
    closed_angle = LaunchConfiguration("closed_angle")
    trigger_button = LaunchConfiguration("trigger_button")
    toggle_mode = LaunchConfiguration("toggle_mode")

    return LaunchDescription([
        DeclareLaunchArgument("servo", default_value="1",
                              description="ID del servo (1 -> /servo1/servo_cmd, 2 -> /servo2/servo_cmd)."),
        DeclareLaunchArgument("button_topic", default_value="/phantom1/button",
                              description="Topico OmniButtonEvent del Geomagic Touch."),
        DeclareLaunchArgument("servo_topic", default_value="",
                              description="Topico Float32 explicito (vacio = /servo<ID>/servo_cmd)."),
        DeclareLaunchArgument("open_angle", default_value="0.0",
                              description="Angulo de apertura en grados."),
        DeclareLaunchArgument("closed_angle", default_value="90.0",
                              description="Angulo de cierre en grados."),
        DeclareLaunchArgument("trigger_button", default_value="grey",
                              description="Boton del Geomagic a usar ('grey' o 'white')."),
        DeclareLaunchArgument("toggle_mode", default_value="true",
                              description="true: alternar abrir/cerrar por click; false: mantener presionado."),
        Node(
            package="griper_control",
            executable="servo_node",
            name="button_to_servo",
            output="screen",
            parameters=[{
                "servo": ParameterValue(servo, value_type=int),
                "button_topic": button_topic,
                "servo_topic": servo_topic,
                "open_angle": ParameterValue(open_angle, value_type=float),
                "closed_angle": ParameterValue(closed_angle, value_type=float),
                "trigger_button": trigger_button,
                "toggle_mode": ParameterValue(toggle_mode, value_type=bool),
            }],
        ),
    ])
