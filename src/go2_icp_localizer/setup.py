from glob import glob

from setuptools import find_packages, setup


package_name = "go2_icp_localizer"


setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Henry",
    maintainer_email="henry@example.com",
    description="Standalone ICP relocalization for the real Go2 FAST-LIO map.",
    license="BSD-3-Clause",
    entry_points={
        "console_scripts": [
            "pcd_icp_localizer = go2_icp_localizer.pcd_icp_localizer:main",
        ],
    },
)
