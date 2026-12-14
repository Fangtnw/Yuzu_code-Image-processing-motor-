from setuptools import find_packages, setup
from glob import glob

package_name = "motor_controller"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/motor_controller"]),
        (f"share/{package_name}", ["package.xml", *glob("*.md")]),
        (f"share/{package_name}/config", glob("config/*.yaml")),
        (f"share/{package_name}/launch", glob("launch/*.launch.py")),
        (f"share/{package_name}/urdf", glob("urdf/*.xacro")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Yuzu Peeler Team",
    maintainer_email="maintainer@example.invalid",
    description="Guarded ROS 2 control, EtherCAT mappings, and operator GUI for the Yuzu peeler.",
    license="MIT",
    entry_points={
        "console_scripts": [
            f"motor1_vertical_slide_guard = {package_name}.motor1_vertical_slide_guard:main",
            f"motor2_yuzu_rotation_guard = {package_name}.motor2_yuzu_rotation_guard:main",
            f"motor3_feed_slide_guard = {package_name}.motor3_feed_slide_guard:main",
            f"motor4_peeling_slide_guard = {package_name}.motor4_peeling_slide_guard:main",
            f"motor5_peeler_orbit_guard = {package_name}.motor5_peeler_orbit_guard:main",
            f"motor6_conveyor_guard = {package_name}.motor6_conveyor_guard:main",
            f"motor7_transfer_slide_guard = {package_name}.motor7_transfer_slide_guard:main",
            f"yuzu_peeler_gui            = {package_name}.yuzu_peeler_gui:main",
        ],
    },
)
