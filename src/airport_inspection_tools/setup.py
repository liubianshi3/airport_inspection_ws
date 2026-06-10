from setuptools import find_packages, setup

package_name = "airport_inspection_tools"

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
    description="Airport inspection tools.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "validate_inspection_config = airport_inspection_tools.validate_inspection_config:main",
            "generate_v22_experiments = airport_inspection_tools.generate_v22_experiments:main",
            "aggregate_results = airport_inspection_tools.aggregate_results:main",
            "generate_paper_figures = airport_inspection_tools.generate_paper_figures:main",
            "generate_tables = airport_inspection_tools.generate_tables:main",
            "select_representative_cases = airport_inspection_tools.select_representative_cases:main",
            "validate_experiment_completeness = airport_inspection_tools.validate_experiment_completeness:main",
            "collect_tire_yolo_dataset = airport_inspection_tools.collect_tire_yolo_dataset:main",
            "generate_airport_nav_map = airport_inspection_tools.generate_airport_nav_map:main",
        ],
    },
)
