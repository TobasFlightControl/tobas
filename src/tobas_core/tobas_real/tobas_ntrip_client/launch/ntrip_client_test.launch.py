from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    caster = LaunchConfiguration("caster").perform(context)
    server_ip = LaunchConfiguration("server_ip").perform(context)
    server_port = int(LaunchConfiguration("server_port").perform(context))
    mount_point = LaunchConfiguration("mount_point").perform(context)
    user_name = LaunchConfiguration("user_name").perform(context)
    password = LaunchConfiguration("password").perform(context)

    # Apply the presets used for testing.
    if not server_ip:
        if caster == "bizstation":
            server_ip = "ntrip1.bizstation.jp"
            if not mount_point:
                mount_point = "3041F3CA"  # Tsukuba, Ibaraki, run as a volunteer base station
        elif caster == "rtk2go":
            server_ip = "rtk2go.com"
            if not mount_point:
                mount_point = "TohokuUniv"

    parameters = [
        {"server_ip": server_ip},
        {"server_port": server_port},
        {"mount_point": mount_point},
        {"user_name": user_name},
        {"password": password},
    ]

    node = Node(
        package="tobas_ntrip_client",
        executable="ntrip_client",
        output="screen",
        parameters=parameters,
    )

    return [node]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "caster",
                default_value="bizstation",
                description='NTRIP caster preset: "bizstation", "rtk2go", or "custom"',
            ),
            DeclareLaunchArgument(
                "server_ip",
                default_value="",
                description="NTRIP caster server IP or hostname (overrides caster preset)",
            ),
            DeclareLaunchArgument(
                "server_port",
                default_value="2101",
                description="NTRIP caster server port",
            ),
            DeclareLaunchArgument(
                "mount_point",
                default_value="",
                description="Mount point name (e.g. 3041F3CA for Tsukuba on bizstation)",
            ),
            DeclareLaunchArgument(
                "user_name",
                default_value="",
                description="Username or email for caster authentication (optional for bizstation)",
            ),
            DeclareLaunchArgument(
                "password",
                default_value="",
                description="Password for caster authentication",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
