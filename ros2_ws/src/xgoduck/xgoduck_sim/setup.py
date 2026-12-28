from glob import glob
from setuptools import find_packages, setup

setup(
    name="xgoduck_sim", version="0.1.0", packages=find_packages(),
    package_data={"xgoduck_sim": ["viewer.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/xgoduck_sim"]),
        ("share/xgoduck_sim", ["package.xml", "README.md"]),
        ("share/xgoduck_sim/launch", glob("launch/*.launch.py")),
        ("share/xgoduck_sim/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools"], zip_safe=True,
    maintainer="dajianli", maintainer_email="8427748+dajianli@users.noreply.github.com",
    description="Velocity-controlled XGO simulation and browser viewer.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "xgoduck_sim = xgoduck_sim.sim_node:main",
        "validate_sim = xgoduck_sim.validate_sim:main",
        "validate_velocity = xgoduck_sim.validate_velocity:main",
        "validate_frames = xgoduck_sim.validate_frames:main",
        "validate_description = xgoduck_sim.validate_description:main",
        "validate_scan = xgoduck_sim.validate_scan:main",
    ]},
)
