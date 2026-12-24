from pathlib import Path

from setuptools import find_packages, setup

package_name = "llm_agent"
# colcon build --symlink-install runs a link to this file from another folder
requirements = Path(__file__).resolve().with_name("requirements.txt")

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=requirements.read_text().split(),
    zip_safe=True,
    maintainer="Arne Noori",
    maintainer_email="arne@arne.noori",
    description="Interfaces with cloud LLMs to convert natural language to structured JSON mission plans",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "llm_agent_node = llm_agent.node:main",
        ],
    },
)
