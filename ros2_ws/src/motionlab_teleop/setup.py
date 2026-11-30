from setuptools import setup

package_name = "motionlab_teleop"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/xbox.launch.py"]),
        ("share/" + package_name + "/config", ["config/teleop.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["xbox_teleop = motionlab_teleop.xbox_teleop:main"]},
)
