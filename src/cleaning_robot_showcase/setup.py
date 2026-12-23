from glob import glob

from setuptools import setup

package_name = "cleaning_robot_showcase"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
        ("share/" + package_name + "/worlds", glob("worlds/*.world")),
        ("share/" + package_name + "/maps", glob("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Asela Madhushanka",
    maintainer_email="asela.m.viraj@gmail.com",
    description="Cleaning robot simulation showcase",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "coverage_cleaner = cleaning_robot_showcase.coverage_cleaner:main",
        "coverage_tracker = cleaning_robot_showcase.coverage_tracker:main",
        "dirt_manager = cleaning_robot_showcase.dirt_manager:main",
        "arm_demo = cleaning_robot_showcase.arm_demo:main",
        "surface_detector = cleaning_robot_showcase.surface_detector:main",
    ]},
)
