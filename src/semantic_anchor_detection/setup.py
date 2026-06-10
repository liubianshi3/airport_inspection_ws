from setuptools import find_packages, setup

package_name = "semantic_anchor_detection"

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
    description="Semantic anchor detection nodes for airport inspection.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "gazebo_truth_anchor_node = semantic_anchor_detection.gazebo_truth_anchor_node:main",
            "simple_vision_anchor_node = semantic_anchor_detection.simple_vision_anchor_node:main",
            "yolo_depth_anchor_node = semantic_anchor_detection.yolo_depth_anchor_node:main",
            "anchor_gate_node = semantic_anchor_detection.anchor_gate_node:main",
            "prior_anchor_node = semantic_anchor_detection.prior_anchor_node:main",
        ],
    },
)
