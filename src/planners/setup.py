from glob import glob
import os

from setuptools import setup

package_name = "planners"

setup(
    name=package_name,
    version="0.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "scripts"), glob("scripts/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Alastair Bradford, Zac Gillerat, Damin Guerin",
    maintainer_email="team@qutmotorsport.com",
    description="Path Planner for mapped tracks",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ft_planner_node = planners.node_ft_planner:main",
            "cone_id_mapper_node = planners.node_cone_id_mapper:main",
            "urinay_path_bridge_node = planners.node_urinay_path_bridge:main",
            "planner_arbiter_node = planners.node_planner_arbiter:main",
            "skidpad_planner_node = planners.node_skidpad_planner:main",
            "skidpad_yolo_warmup = planners.skidpad_yolo_warmup:main",
            "fsd_path_planner_node = planners.node_fsd_path_planner:main",
        ],
    },
)
