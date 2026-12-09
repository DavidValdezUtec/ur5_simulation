"""Llama al nodo controlador ur5_controller (y opcionalmente al nodo de
feedback háptico ur5_torque) con sus argumentos y define el namespace de cada
robot.

Un launch por robot: los nodos quedan como /<robot_id>/ur5_ik_node y
/<robot_id>/force_feedback_publisher, asi r1 y r2 no se mezclan en rqt_graph
ni en ros2 param, y al detener el grupo de procesos del launch se apagan
ambos nodos a la vez.

Los parametros (incluido robot_description post-xacro) llegan en un YAML con
claves por nodo ('/**/ur5_ik_node' y '/**/force_feedback_publisher') que arma
el panel (ver RobotsLaunchModule.escribir_params_controller). 'nmspace' /
'namespace' se fuerzan al robot_id para que namespace y topicos no puedan
quedar desalineados.

Uso:
  ros2 launch ur5e_bringup controller.launch.py robot_id:=r1 \
      params_file:=$HOME/.ros/ur5_panel/r1_controller_params.yaml \
      launch_feedback:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    robot_id = LaunchConfiguration("robot_id")
    params_file = LaunchConfiguration("params_file")
    launch_feedback = LaunchConfiguration("launch_feedback")
    launch_servo = LaunchConfiguration("launch_servo")
    force_escala = LaunchConfiguration("force_escala")

    return LaunchDescription([
        DeclareLaunchArgument(
            "robot_id",
            default_value="r1",
            description="Robot a controlar (r1, r2): namespace del nodo y prefijo de sus topicos.",
        ),
        DeclareLaunchArgument(
            "params_file",
            description="YAML con los parametros de ur5_ik_node, force_feedback_publisher y button_to_servo.",
        ),
        DeclareLaunchArgument(
            "launch_feedback",
            default_value="false",
            description="Lanzar feedback_node (ur5_torque) junto al controlador.",
        ),
        DeclareLaunchArgument(
            "launch_servo",
            default_value="false",
            description="Lanzar servo_node (griper_control) junto al controlador para la pinza ESP32.",
        ),
        DeclareLaunchArgument(
            "force_escala",
            default_value="0.0075",
            description="Factor de escala entre la fuerza medida en el UR y la enviada al haptico.",
        ),
        Node(
            package="ur5_controller",
            executable="controller_node",
            name="ur5_ik_node",
            namespace=robot_id,
            output="screen",
            emulate_tty=True,
            parameters=[params_file, {"nmspace": robot_id}],
        ),
        Node(
            package="ur5_torque",
            executable="feedback_node",
            name="force_feedback_publisher",
            namespace=robot_id,
            output="screen",
            emulate_tty=True,
            parameters=[
                params_file,
                {
                    "namespace": robot_id,
                    "force_escala": ParameterValue(force_escala, value_type=float),
                },
            ],
            condition=IfCondition(launch_feedback),
        ),
        Node(
            package="griper_control",
            executable="servo_node",
            name="button_to_servo",
            namespace=robot_id,
            output="screen",
            emulate_tty=True,
            parameters=[params_file],
            condition=IfCondition(launch_servo),
        ),
    ])
