"""Independent composition of installed vendor drivers and ROS navigation."""
from charging_robot.paths import PROJECT_ROOT
from pathlib import Path
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, GroupAction, ExecuteProcess, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap


def include(package, name, **arguments):
    path = Path(get_package_share_directory(package))/'launch'/name
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=arguments.items())


def build(context):
    mode=LaunchConfiguration('mode').perform(context)
    nodes=[]
    if mode=='devices':
        prefix=os.environ.get('CHARGING_GATED_DRIVER_PREFIX','')
        if not prefix:raise RuntimeError('Set CHARGING_GATED_DRIVER_PREFIX to a reviewed gated-driver installation')
        expected=(Path(prefix)/'share/turn_on_ychd_robot').resolve()
        if Path(get_package_share_directory('turn_on_ychd_robot')).resolve()!=expected:
            raise RuntimeError('请通过本项目 start.sh 加载专用驱动；拒绝启动原厂旁路驱动')
        return [GroupAction([SetRemap(src='/cmd_vel',dst='/charging_control/chassis'),
                    include('turn_on_ychd_robot','turn_on_ychd_robot.launch.py')]),
                include('lslidar_driver','lsm10p_uart_launch.py'),
                ExecuteProcess(cmd=[str(PROJECT_ROOT/'raw-odom-tools/bin/raw_odom_relay')],output='screen'),
                ExecuteProcess(cmd=['/usr/bin/python3',str(PROJECT_ROOT/'control_arbiter_node.py'),'--live'],output='screen')]
    if mode=='mapping':
        nodes.append(Node(package='slam_gmapping', executable='slam_gmapping',
                          output='screen',parameters=[{'use_sim_time':False}]))
    elif mode=='navigation':
        map_file=LaunchConfiguration('map').perform(context)
        if not Path(map_file).is_file(): raise RuntimeError('请选择已保存地图')
        params_file=os.environ.get('CHARGING_NAV2_PARAMS','')
        if not params_file or not Path(params_file).is_file():raise RuntimeError('Set CHARGING_NAV2_PARAMS to reviewed local navigation parameters')
        if Path(params_file).resolve()==(PROJECT_ROOT/'examples/nav2.placeholder.yaml').resolve():raise RuntimeError('占位文件不能用于导航')
        from charging_robot.navigation.wall_band import navigation_parameters
        source=Path(params_file)
        params=navigation_parameters(source,map_file,LaunchConfiguration('map_sha',default='').perform(context))
        actions=[SetRemap(src='/cmd_vel',dst='/charging_control/navigation')]
        if params!=str(source):
            overlay=PROJECT_ROOT/'wall_overlay'
            if not (overlay/'lib'/'libcharging_wall_layer.so').is_file():
                raise RuntimeError('短墙禁行层缺失，已拒绝启动导航')
            actions.append(SetEnvironmentVariable('AMENT_PREFIX_PATH',
                           str(overlay)+':'+context.environment.get('AMENT_PREFIX_PATH','')))
        actions.append(include('nav2_bringup','bringup_launch.py',map=map_file,
                     params_file=params,use_sim_time='false',slam='False',autostart='true',
                     use_composition='True',use_respawn='false'))
        nodes.append(GroupAction(actions))
    else: raise ValueError('mode must be devices, mapping or navigation')
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('mode',default_value='mapping'),
        DeclareLaunchArgument('map',default_value=''),DeclareLaunchArgument('map_sha',default_value=''),OpaqueFunction(function=build)])
