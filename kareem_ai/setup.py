from glob import glob
from setuptools import setup

NAME = "hazard_ai"
setup(
    name=NAME,
    version="0.1.0",
    packages=[NAME],
    py_modules=["mlx_sim", "thermal_core", "hazard_event", "virtual_thermal"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + NAME]),
        ("share/" + NAME, ["package.xml"]),
        ("share/" + NAME + "/model", ["model/forest_v3.json"]),
        ("share/" + NAME + "/config", glob("config/*.yaml")),
        ("share/" + NAME + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Kareem",
    maintainer_email="kareem@todo.invalid",
    description="HazardScout virtual heat camera and hazard events (simulated heat)",
    license="TODO",
    entry_points={"console_scripts": [
        "thermal_node = hazard_ai.thermal_node:main",
        "hazard_detector = hazard_ai.detector_node:main",
        "frame_player = hazard_ai.frame_player_node:main",
    ]},
)
