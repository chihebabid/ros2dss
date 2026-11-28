import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def resolve(path: str, models_dir: str, include_models: bool) -> str:
    """A file is looked for in the models directory if include_models is set, or if it does not exist as given."""
    if include_models or (not os.path.isabs(path) and not os.path.exists(path)
                          and os.path.exists(os.path.join(models_dir, path))):
        return os.path.join(models_dir, path)
    return os.path.abspath(path)


def generate_nodes(context: LaunchContext, models_dir: str):
    files_string = LaunchConfiguration('files').perform(context)
    enable_reduction = LaunchConfiguration('enable_reduction').perform(context) == 'true'
    include_models = LaunchConfiguration('include_models').perform(context) == 'true'
    formulas = LaunchConfiguration('formulas').perform(context)
    fairness = LaunchConfiguration('fairness').perform(context) == 'true'
    quit_after = LaunchConfiguration('quit').perform(context) == 'true'
    dot_output = LaunchConfiguration('dot_output').perform(context) == 'true'

    files = [f.strip() for f in files_string.split(',') if f.strip()]
    if not files:
        raise RuntimeError("No Petri net file given: use files:=<file1,file2,...>")

    options = []
    if enable_reduction:
        options.append('-r')
    if dot_output:
        options.append('--dot-output')

    # One node per module: it builds the state space of its module, then checks the properties it is asked for,
    # until the command QUIT
    nodes = [Node(package='ros2dss_project', executable='ros2dss', output='screen',
                  arguments=[resolve(filename, models_dir, include_models)] + options)
             for filename in files]
    # The properties are sent to the nodes of their modules by ros2dss_checker, which then sends QUIT (unless
    # quit:=false: the nodes keep running, other properties can be checked with ros2dss_checker)
    if formulas:
        checker_options = [resolve(formulas, models_dir, include_models)]
        if fairness:
            checker_options.append('--fairness')
        if quit_after:
            checker_options.append('--quit')
        nodes.append(Node(package='ros2dss_project', executable='ros2dss_checker', output='screen',
                          arguments=checker_options))
    return nodes


def generate_launch_description():
    models_dir = os.path.join(get_package_share_directory('ros2dss_project'), 'models')

    return LaunchDescription([
        DeclareLaunchArgument('files', default_value='',
                              description='Comma-separated list of Petri net files, one per module '
                                          '(e.g. file1.pn,file2.pn,...)'),
        DeclareLaunchArgument('enable_reduction', default_value='false',
                              description='Reduce the metastates by bisimulation (true/false)'),
        DeclareLaunchArgument('include_models', default_value='false',
                              description='Look for the files in the installed models directory (true/false); '
                                          'a file that does not exist as given is looked for there anyway'),
        DeclareLaunchArgument('formulas', default_value='',
                              description='LTL\\X properties to check once the DSS is built, one formula per line '
                                          '(sent to the nodes by ros2dss_checker; empty: none, the nodes run until '
                                          'QUIT)'),
        DeclareLaunchArgument('fairness', default_value='false',
                              description='Model checking under fairness of the synchronisations (true/false)'),
        DeclareLaunchArgument('quit', default_value='true',
                              description='With formulas: send QUIT to the nodes once the properties are checked '
                                          '(true/false)'),
        DeclareLaunchArgument('dot_output', default_value='false',
                              description='Every node saves the graph of its module in <its file>.dot (true/false)'),
        OpaqueFunction(function=lambda context: generate_nodes(context, models_dir)),
    ])
