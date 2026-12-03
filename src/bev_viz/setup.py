from glob import glob
import os
from setuptools import setup

package_name = "bev_viz"

setup(
    name=package_name,
    version="0.1.0",
    packages=[
        package_name,
    ],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="QUT Motorsport",
    maintainer_email="team@qutmotorsport.com",
    description="BEV visualization node (read-only): cone map + midline path -> bgr8 image.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "node_bev_viz = " + package_name + ".node_bev_viz:main",
        ],
    },
)
