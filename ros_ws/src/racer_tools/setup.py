from setuptools import find_packages, setup

package_name = "racer_tools"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="cameronjim",
    maintainer_email="64621038+cameronjim@users.noreply.github.com",
    description=(
        "Teleop, bag utilities, timing-gate reader (roadmap milestone 1: keyboard_teleop_node; "
        "milestone 3: raceline_publisher_node; milestone 5: twist_teleop_adapter_node; "
        "roadmap 2.3: lidar_check; optional cameras: camera_check; PLAN_PNP P1: pnp_monitor_node)."
    ),
    license="TODO: License declaration",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "keyboard_teleop_node = racer_tools.keyboard_teleop_node:main",
            "raceline_publisher_node = racer_tools.raceline_publisher_node:main",
            "twist_teleop_adapter_node = racer_tools.twist_teleop_adapter_node:main",
            "lidar_check = racer_tools.lidar_check_node:main",
            "camera_check = racer_tools.camera_check_node:main",
            "pnp_monitor_node = racer_tools.pnp_monitor_node:main",
        ],
    },
)
