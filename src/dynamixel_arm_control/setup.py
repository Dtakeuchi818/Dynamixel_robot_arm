from glob import glob
from setuptools import find_packages, setup

package_name = "dynamixel_arm_control"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Dynamixel Arm Maintainer",
    maintainer_email="maintainer@example.com",
    description="制御権管理、指令ルーティング、リーダー変換",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "mode_manager = dynamixel_arm_control.mode_manager:main",
        "command_router = dynamixel_arm_control.command_router:main",
        "leader_follower_mapper = dynamixel_arm_control.leader_follower_mapper:main",
    ]},
)

