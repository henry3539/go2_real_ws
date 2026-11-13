from glob import glob
from setuptools import find_packages, setup

package_name = "go2_drift_diagnostics"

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
    description="Read-only Go2 localization drift experiment recorder and analyzer.",
    license="BSD-3-Clause",
    entry_points={"console_scripts": [
        "diagnostic_manager = go2_drift_diagnostics.diagnostic_manager:main",
        "analyze_experiment = go2_drift_diagnostics.analyze_experiment:main",
        "compare_experiments = go2_drift_diagnostics.compare_experiments:main",
        "generate_report = go2_drift_diagnostics.generate_report:main",
    ]},
)
