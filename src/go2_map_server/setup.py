from glob import glob

from setuptools import setup


package_name = "go2_map_server"


setup(
    name=package_name,
    version="0.1.0",
    packages=[],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Henry",
    maintainer_email="henry@example.com",
    description="Launch the Nav2 map server for the generated Go2 occupancy map.",
    license="BSD-3-Clause",
)
