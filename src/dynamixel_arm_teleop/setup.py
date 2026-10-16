from glob import glob
from setuptools import find_packages, setup

package_name = "dynamixel_arm_teleop"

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
    description="MoveIt Servoへ送るキーボード操作ノード",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "keyboard_servo = dynamixel_arm_teleop.keyboard_servo:main",
        "gamepad_servo = dynamixel_arm_teleop.gamepad_servo:main",
    ]},
)
