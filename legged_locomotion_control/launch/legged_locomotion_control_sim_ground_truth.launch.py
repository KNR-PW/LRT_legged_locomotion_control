# Copyright (c) 2026, Bartłomiej Krajewski
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <http://www.gnu.org/licenses/>.

"""
Simulation (Gazebo) only, without the state estimator: MPC and WBC use the ground truth odometry
of Gazebo (/odom, base pose in world, twist in base frame). All nodes use simulation clock.
Robot simulation has to be started before (ros2 launch meldog_description meldog_chained_gazebo.launch.py).

Whole body controller and MPC controller, activated in this order:

  1. WBC is activated after its configuration (odometry comes from Gazebo, it stands without policy),
  2. MPC is activated when WBC is active (or after its configuration, with use_wbc:=false).

All nodes are configured at start. Every node is activated only once, after its own
deactivation it has to be activated by hand (ros2 lifecycle set <node> activate).
With use_wbc:=false MPC sends joint trajectory to the robot (MRT control) and WBC is not started.

With use_planar_terrain:=true the plane decomposition node (convex_plane_decomposition_ros) segments
the elevation map (elevation_topic, in the world frame) into planes, MPC uses its /planar_terrain.
Without it MPC uses flat ground at z = 0.
"""

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, NotSubstitution, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState, StateTransition
from launch_ros.events.matchers import matches_node_name
from launch_ros.substitutions import FindPackageShare

from lifecycle_msgs.msg import Transition

WBC = '/legged_whole_body_controller'
MPC = '/legged_locomotion_mpc_controller'

# Ground truth odometry of Gazebo, used instead of the state estimator output (/estimator_odom)
GROUND_TRUTH_ODOMETRY = '/odom'


def package_launch(package, launch_file, arguments, condition=None):
    # Scoped, otherwise launch arguments of one package (config_directory_path, urdf_path,
    # parameters_file, ...) would be used by the packages included after it
    return GroupAction(
        actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
            launch_arguments=arguments.items())],
        scoped=True,
        condition=condition)


def activation_sequencer():
    # Last transition (start state, goal state) of every node and nodes already activated
    transitions = {}
    activated = set()

    def configured(node):
        return transitions.get(node) == ('configuring', 'inactive')

    def active(node):
        return transitions.get(node, (None, None))[1] == 'active'

    def activate(node, reason):
        activated.add(node)
        return [
            LogInfo(msg=f'Activating {node} ({reason})'),
            EmitEvent(event=ChangeState(
                lifecycle_node_matcher=matches_node_name(node),
                transition_id=Transition.TRANSITION_ACTIVATE)),
        ]

    def on_transition(context):
        event = context.locals.event
        transitions[event.action.node_name] = (event.start_state, event.goal_state)

        use_wbc = IfCondition(LaunchConfiguration('use_wbc')).evaluate(context)
        actions = []

        # Odometry comes from Gazebo, so WBC does not wait for the state estimator
        if use_wbc and WBC not in activated and configured(WBC):
            actions += activate(WBC, 'configured, ground truth odometry')

        if MPC not in activated and configured(MPC):
            if use_wbc and active(WBC):
                actions += activate(MPC, f'{WBC} is active')
            elif not use_wbc:
                actions += activate(MPC, 'configured, ground truth odometry')

        return actions

    return RegisterEventHandler(OnStateTransition(
        matcher=lambda event: isinstance(event, StateTransition),
        entities=[OpaqueFunction(function=on_transition)]))


def generate_launch_description():
    # Simulation only, ground truth odometry exists only in Gazebo
    use_sim_time = 'true'
    use_wbc = LaunchConfiguration('use_wbc')

    arguments = [
        DeclareLaunchArgument(
            'use_wbc', default_value='true',
            description='true: MPC -> WBC -> robot, false: MPC (MRT control) -> robot'),
        DeclareLaunchArgument(
            'use_planar_terrain', default_value='false',
            description='Start plane decomposition node, MPC uses /planar_terrain'),
        DeclareLaunchArgument(
            'elevation_topic', default_value='/elevation',
            description='Elevation map (grid_map_msgs/GridMap) for the plane decomposition node'),
    ]

    # Plane decomposition of the elevation map, its /planar_terrain is used by MPC.
    # Pipeline parameters from convex_plane_decomposition_ros, terrain is published in the world frame
    decomposition_config = PathJoinSubstitution([FindPackageShare('convex_plane_decomposition_ros'), 'config'])
    planar_terrain = Node(
        package='convex_plane_decomposition_ros',
        executable='convex_plane_decomposition_ros_node',
        name='convex_plane_decomposition_ros_node',
        output='screen',
        parameters=[
            PathJoinSubstitution([decomposition_config, 'parameters.yaml']),
            PathJoinSubstitution([decomposition_config, 'node.yaml']),
            {
                'use_sim_time': True,
                'elevation_topic': LaunchConfiguration('elevation_topic'),
                'target_frame_id': 'world',
                'frequency': 10.0,
                'planar_terrain_layers': ['elevation', 'smooth_planar'],
            },
        ],
        condition=IfCondition(LaunchConfiguration('use_planar_terrain')))

    # Configured at start, activated by the sequencer
    wbc = package_launch(
        'legged_whole_body_control_ros2', 'legged_whole_body_controller.launch.py', {
            'use_sim_time': use_sim_time,
            'activate': 'false',
            'odometry_topic': GROUND_TRUTH_ODOMETRY,
        },
        condition=IfCondition(use_wbc))

    mpc = package_launch(
        'legged_locomotion_mpc_ros2', 'legged_locomotion_mpc_controller.launch.py', {
            'use_sim_time': use_sim_time,
            'use_mrt_control': NotSubstitution(use_wbc),
            'activate': 'false',
            'odometry_topic': GROUND_TRUTH_ODOMETRY,
        })

    # Registered before nodes are started, so no transition is missed
    return LaunchDescription(arguments + [activation_sequencer(), planar_terrain, wbc, mpc])
