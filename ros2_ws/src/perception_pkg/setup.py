from setuptools import find_packages, setup

package_name = "perception_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/perception.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Student",
    maintainer_email="student@example.com",
    description="OpenCV color detection nodes for the Panda sorter.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "color_detector = perception_pkg.color_detector:main",
            "depth_monitor = perception_pkg.depth_monitor:main",
        ],
    },
)
