"""Cartographie : mapping_bridge + slam_toolbox. À lancer en plus du programme « robot ».

  ros2 launch robot_mapping cartographie.launch.py               rover qui roule (encodeurs)
  ros2 launch robot_mapping cartographie.launch.py roues:=false  sans le Mega, rover poussé à la main
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, RegisterEventHandler,
                            SetLaunchConfiguration)
from launch.conditions import IfCondition, UnlessCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterFile, ParameterValue
from launch_ros.substitutions import FindPackageShare
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    roues = LaunchConfiguration('roues')
    params = ParameterFile(PathJoinSubstitution(
        [FindPackageShare('robot_mapping'), 'config', 'cartographie.yaml']), allow_substs=True)
    slam = LifecycleNode(package='slam_toolbox', executable='async_slam_toolbox_node',
                         name='slam_toolbox', namespace='', output='screen', parameters=[params])

    def change(transition):
        return EmitEvent(event=ChangeState(lifecycle_node_matcher=matches_action(slam),
                                           transition_id=transition))

    return LaunchDescription([
        DeclareLaunchArgument('roues', default_value='true',
                              description='false : pas d\'encodeurs, chaque tour de lidar compte'),
        SetLaunchConfiguration('pas_distance', '0.2', condition=IfCondition(roues)),
        SetLaunchConfiguration('pas_rotation', '0.2', condition=IfCondition(roues)),
        # Sans encodeurs, slam_toolbox croirait le rover immobile et n'ajouterait plus rien
        SetLaunchConfiguration('pas_distance', '0.0', condition=UnlessCondition(roues)),
        SetLaunchConfiguration('pas_rotation', '0.0', condition=UnlessCondition(roues)),
        Node(package='robot_mapping', executable='mapping_bridge', output='screen',
             # Sans encodeurs, le rover est poussé à la main : ce n'est pas une raison de s'arrêter
             parameters=[params, {'pause_if_lifted': ParameterValue(roues, value_type=bool)}]),
        # slam_toolbox est un nœud « lifecycle » : il faut le configurer puis l'activer
        slam,
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=slam, start_state='configuring', goal_state='inactive',
            entities=[change(Transition.TRANSITION_ACTIVATE)])),
        change(Transition.TRANSITION_CONFIGURE),
    ])
