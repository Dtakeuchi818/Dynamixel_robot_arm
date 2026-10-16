from setuptools import find_packages, setup

package_name = "dynamixel_arm_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Dynamixel Arm Maintainer",
    maintainer_email="maintainer@example.com",
    description="DynamixelアームのROS 2入出力ノードと簡易関節シミュレータ",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "motor_io_node = dynamixel_arm_driver.motor_io_node:main",
        "joint_command_simulator = dynamixel_arm_driver.joint_command_simulator:main",
    ]},
)
