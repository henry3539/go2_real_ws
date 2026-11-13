from setuptools import setup

package_name = "pcd_converter"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Henry",
    maintainer_email="henry@example.com",
    description="Convert PCD point clouds into Nav2 PGM and YAML occupancy maps.",
    license="BSD-3-Clause",
    entry_points={"console_scripts": [
        "convert_pcd_to_nav2_map = pcd_converter.convert_pcd_to_nav2_map:main",
    ]},
)
