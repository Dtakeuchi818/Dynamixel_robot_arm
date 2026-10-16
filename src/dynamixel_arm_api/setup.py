from setuptools import find_packages, setup

package_name = "dynamixel_arm_api"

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
    description="LeRobot等から利用するDynamixelアーム制御API",
    license="Apache-2.0",
)
