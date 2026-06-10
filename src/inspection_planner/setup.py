from setuptools import find_packages, setup

package_name = "inspection_planner"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="luzhiqiang",
    maintainer_email="17515135916@163.com",
    description="Inspection viewpoint planner.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "initial_viewpoint_generator = inspection_planner.initial_viewpoint_generator:main",
            "observation_viewpoint_generator = inspection_planner.observation_viewpoint_generator:main",
        ],
    },
)
