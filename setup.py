from setuptools import setup

package_name = "nanoradar_driver"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md", "LICENSE"]),
        ("share/" + package_name + "/config", ["config/sr75.yaml", "config/sr73f.yaml"]),
        ("share/" + package_name + "/launch", ["launch/sr75.launch.py", "launch/sr73f.launch.py"]),
        ("share/" + package_name + "/scripts", ["scripts/setup_can.sh", "scripts/capture_can.sh"]),
    ],
    install_requires=["setuptools", "python-can>=4"],
    tests_require=["pytest"],
    zip_safe=False,
    maintainer="Nanoradar SR75 Driver maintainers",
    maintainer_email="maintainers@example.com",
    description="Receive-only SocketCAN driver for Nanoradar SR75 and SR73F object output",
    license="Apache-2.0",
    entry_points={"console_scripts": ["radar_node = nanoradar_driver.radar_node:main"]},
)
