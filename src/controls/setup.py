from setuptools import find_packages, setup
from glob import glob

setup(
    name="controls", version="0.1.0", packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/controls"]),
        ("share/controls", ["package.xml", "README.md"]),
        ("share/controls/config", glob("config/*.json")),
    ],
    install_requires=["setuptools", "numpy"], zip_safe=False,
    maintainer="FORGE developers", maintainer_email="forge@example.invalid",
    description="Coordinated FORGE arm/chassis motion with selectable welding-tool profiles", license="Proprietary",
    entry_points={"console_scripts": ["preview_weave = controls.tools.runtime:weave_main",
                                     "main_program = controls.tools.runtime:main",
                                     "main_2 = controls.tools.runtime:main2",
            "main_3 = controls.tools.runtime:main3",
                                     "control_weld = controls.tools.runtime:main"]},
)
