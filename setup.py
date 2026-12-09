from glob import glob

from setuptools import find_packages, setup


package_name = "mera_burger"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "tests"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Sensor control project",
    maintainer_email="maintainer@example.invalid",
    description="Mera trajectory tracking for TurtleBot3 Burger simulation.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": ["mera_tracker = mera_burger.tracking_node:main"],
    },
)
