"""Install the physical XGO Duck runtime adapter."""
from setuptools import find_packages, setup

setup(
    name="xgoduck_bridge",
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/xgoduck_bridge"]),
        ("share/xgoduck_bridge", ["package.xml", "README.md"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="dajianli",
    maintainer_email="8427748+dajianli@users.noreply.github.com",
    description="ROS 2 status and velocity adapter for the XGO Duck HTTP runtime.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
        "xgoduck_bridge = xgoduck_bridge.node:main",
        "xgoduck_probe = xgoduck_bridge.client:main",
    ]},
)
