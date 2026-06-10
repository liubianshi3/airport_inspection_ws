from setuptools import find_packages, setup

package_name = "inspection_manager"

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
    description="Airport inspection task manager.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "task_manager_node = inspection_manager.task_manager_node:main",
            "fake_experiment_run = inspection_manager.fake_experiment_run:main",
            "tire_search_scan_node = inspection_manager.tire_search_scan_node:main",
        ],
    },
)
