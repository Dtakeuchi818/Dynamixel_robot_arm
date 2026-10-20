from glob import glob
from setuptools import find_packages, setup

package_name = "dynamixel_arm_tools"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Dynamixel Arm Maintainer",
    maintainer_email="maintainer@example.com",
    description="Dynamixelアームの設定検査、バス走査、RViz可視化ツール",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "scan_bus = dynamixel_arm_tools.scan_bus:main",
        "inspect_config = dynamixel_arm_tools.inspect_config:main",
        "check_motor = dynamixel_arm_tools.check_motor:main",
        "gripper_keyboard = dynamixel_arm_tools.gripper_keyboard:main",
        "teach_repeat = dynamixel_arm_tools.teach_repeat:main",
        "trajectory_visualizer = dynamixel_arm_tools.trajectory_visualizer:main",
    ]},
)
