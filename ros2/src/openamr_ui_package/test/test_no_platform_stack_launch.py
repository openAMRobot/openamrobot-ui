"""
No UI launch file starts nav2_bringup, slam_toolbox, a map_server or AMCL (#32).

The robot platform runs the one navigation stack. A UI launch file that starts
any part of a second one fails here, whatever form the launch takes: a Node or
LifecycleNode of the package, an IncludeLaunchDescription of its launch files,
or an ExecuteProcess running ``ros2 launch`` / ``ros2 run`` for it.

The launch files are parsed, not executed and not grepped: the UI's own launch
files name platform topics and services such as ``/amcl/get_state`` and
``/map_server/get_state`` (rosbridge allowlist), which are reads, not starts.

Pure test: imports nothing from ROS, so it runs with
``python3 -m pytest test/test_no_platform_stack_launch.py``.
"""

import ast
import glob
import os
import re

PACKAGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIR = os.path.dirname(PACKAGE_DIR)

# Packages of the platform's navigation stack. Their names appear in a launch
# file only to start something from them.
FORBIDDEN_PACKAGES = {'nav2_bringup', 'slam_toolbox', 'nav2_map_server', 'nav2_amcl'}
# Executables of those packages.
FORBIDDEN_EXECUTABLES = {
    'map_server', 'amcl',
    'async_slam_toolbox_node', 'sync_slam_toolbox_node',
    'localization_slam_toolbox_node', 'lifelong_slam_toolbox_node',
}

# map_server_launch.py starts nav2_map_server; openamrobot-ui#41 deletes it.
# Listed here, by exact path, until #41 is merged; the last test below fails
# once the file is gone, so the entry has to be removed then.
REMOVED_BY_41 = {'openamr_ui_package/launch/map_server_launch.py'}


def ui_launch_files():
    """Return every launch file of every UI package under ros2/src."""
    found = []
    for package in sorted(glob.glob(os.path.join(SRC_DIR, '*', 'package.xml'))):
        launch_dir = os.path.join(os.path.dirname(package), 'launch')
        for pattern in ('*.py', '*.xml', '*.yaml', '*.yml'):
            found += glob.glob(os.path.join(launch_dir, '**', pattern), recursive=True)
    return sorted(found)


def _strings(node):
    """Yield every string constant under an AST node."""
    for child in ast.walk(node):
        if isinstance(child, ast.Constant) and isinstance(child.value, str):
            yield child.value


def _command_words(value):
    return [word for word in re.split(r'[\s/]+', value) if word]


def starts_in_python(source):
    """Return what a Python launch source starts from the forbidden set."""
    hits = set()
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Constant) and node.value in FORBIDDEN_PACKAGES:
            hits.add(node.value)
        if not isinstance(node, ast.Call):
            continue
        for keyword in node.keywords:
            if keyword.arg in ('executable', 'node_executable', 'exec'):
                hits.update(s for s in _strings(keyword.value) if s in FORBIDDEN_EXECUTABLES)
            if keyword.arg == 'cmd':
                words = [w for s in _strings(keyword.value) for w in _command_words(s)]
                if 'ros2' in words and ({'launch', 'run'} & set(words)):
                    forbidden = FORBIDDEN_PACKAGES | FORBIDDEN_EXECUTABLES
                    hits.update(w for w in words if w in forbidden)
    return hits


def starts_in_markup(source):
    """Return what an XML or YAML launch source starts from the forbidden set."""
    hits = set()
    for name in re.findall(r'\bpkg\s*[=:]\s*["\']?([\w-]+)', source):
        if name in FORBIDDEN_PACKAGES:
            hits.add(name)
    for name in re.findall(r'\bexec\s*[=:]\s*["\']?([\w-]+)', source):
        if name in FORBIDDEN_EXECUTABLES:
            hits.add(name)
    for name in re.findall(r'\$\(find-pkg-share\s+([\w-]+)\)', source):
        if name in FORBIDDEN_PACKAGES:
            hits.add(name)
    return hits


def starts(path):
    with open(path, encoding='utf-8') as source:
        text = source.read()
    return starts_in_python(text) if path.endswith('.py') else starts_in_markup(text)


def _relative(path):
    return os.path.relpath(path, SRC_DIR).replace(os.sep, '/')


def test_the_scan_sees_the_ui_launch_files():
    names = {_relative(p) for p in ui_launch_files()}
    assert 'openamr_ui_bringup/launch/ui.launch.py' in names
    assert 'openamr_ui_package/launch/new_ui_launch.py' in names


def test_no_ui_launch_file_starts_the_platform_navigation_stack():
    offenders = {}
    for path in ui_launch_files():
        if _relative(path) in REMOVED_BY_41:
            continue
        found = starts(path)
        if found:
            offenders[_relative(path)] = sorted(found)
    assert offenders == {}


def test_the_detector_catches_each_way_of_starting_the_stack():
    cases = {
        "Node(package='nav2_amcl', executable='amcl')": {'nav2_amcl', 'amcl'},
        "LifecycleNode(package='nav2_map_server', executable='map_server')":
            {'nav2_map_server', 'map_server'},
        'IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join('
        "get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')))":
            {'nav2_bringup'},
        "IncludeLaunchDescription(PathJoinSubstitution([FindPackageShare('slam_toolbox'),"
        " 'launch', 'online_async_launch.py']))": {'slam_toolbox'},
        "ExecuteProcess(cmd=['ros2', 'launch', 'slam_toolbox', 'online_async_launch.py'])":
            {'slam_toolbox'},
        "ExecuteProcess(cmd=['ros2 run nav2_map_server map_server'], shell=True)":
            {'nav2_map_server', 'map_server'},
        "Node(package=pkg, executable='async_slam_toolbox_node')": {'async_slam_toolbox_node'},
    }
    for source, expected in cases.items():
        assert starts_in_python(source) == expected, source
    assert starts_in_markup('<node pkg="nav2_amcl" exec="amcl"/>') == {'nav2_amcl', 'amcl'}
    assert starts_in_markup('<include file="$(find-pkg-share nav2_bringup)/launch/x.py"/>') == {
        'nav2_bringup'}
    yaml_launch = '- node:\n    pkg: slam_toolbox\n    exec: sync_slam_toolbox_node\n'
    assert starts_in_markup(yaml_launch) == {'slam_toolbox', 'sync_slam_toolbox_node'}


def test_platform_topic_and_service_names_are_not_starts():
    source = (
        "ALLOW = ['/ui/amcl_pose', '/map_server/get_state', '/amcl/change_state',"
        " '/map_server/load_map', '/slam_toolbox/save_map']\n"
        "Node(package='openamr_ui_package', executable='map_qos_relay')\n"
        "Node(package='rosapi', executable='rosapi_node')\n"
    )
    assert starts_in_python(source) == set()


def test_the_map_server_launch_exception_ends_with_41():
    # Fails once openamrobot-ui#41 has removed the file: delete REMOVED_BY_41 then.
    for rel in REMOVED_BY_41:
        path = os.path.join(SRC_DIR, rel)
        assert os.path.exists(path), f'{rel} is gone: remove it from REMOVED_BY_41'
        assert starts(path), f'{rel} no longer starts anything: remove it from REMOVED_BY_41'
