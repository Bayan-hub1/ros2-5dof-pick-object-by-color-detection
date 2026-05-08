from setuptools import find_packages, setup

package_name = "moveit_config"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (
            f"share/{package_name}/launch",
            ["launch/demo.launch.py", "launch/rviz.launch.py"],
        ),
        (
            f"share/{package_name}/config",
            [
                "config/planner.yaml",
                "config/five_dof_arm.srdf",
                "config/kinematics.yaml",
                "config/joint_limits.yaml",
                "config/moveit_controllers.yaml",
                "config/ompl_planning.yaml",
                "config/moveit.rviz",
            ],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Student",
    maintainer_email="student@example.com",
    description="Panda planning and actuation pipeline for the color sorter.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "motion_executor = moveit_config.motion_executor:main",
        ],
    },
)
