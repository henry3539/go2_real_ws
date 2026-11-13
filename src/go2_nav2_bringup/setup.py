from glob import glob
import os

from setuptools import setup


package_name = "go2_nav2_bringup"


setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name), ["README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Henry",
    maintainer_email="henry@example.com",
    description="Standalone Nav2 navigation bringup for the Go2 real-robot workspace.",
    license="BSD-3-Clause",
)
