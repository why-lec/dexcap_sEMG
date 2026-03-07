from setuptools import setup

package_name = "trigno_emg_ros2"

setup(
    name=package_name,
    version="0.0.1",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="user",
    maintainer_email="user@example.com",
    description="ROS2 node publishing Delsys Trigno EMG packets with ROS timestamps.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "trigno_emg_node = trigno_emg_ros2.node_trigno_emg:main",
        ],
    },
)