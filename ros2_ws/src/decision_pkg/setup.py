from setuptools import find_packages, setup

package_name = "decision_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (f"share/{package_name}/launch", ["launch/decision.launch.py"]),
        (f"share/{package_name}/config", ["config/decision.yaml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Student",
    maintainer_email="student@example.com",
    description="Color sorting coordinator for Panda simulation.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "decision_node = decision_pkg.decision_node:main",
        ],
    },
)
