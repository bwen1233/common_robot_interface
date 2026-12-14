# -*- coding: utf-8 -*-
"""Setup file for Common Robot Interface.
"""

from setuptools import setup, find_namespace_packages

with open("README.md", "r", encoding="utf-8") as f:
    long_description = f.read()

setup(
    name="common_robot_interface",
    version="0.5.0",
    description="Common Robot Interface",
    license="GPLv3",
    long_description=long_description,
    authors="John Lloyd, Nathan Lepora",
    author_emaila="j.lloyd@bristol.ac.uk, n.lepora@bristol.ac.uk",
    url="https://github.com/dexterousrobot/common_robot_interface",
    # find every subpackage (several have no __init__.py) instead of a hand-written list
    packages=find_namespace_packages(include=["cri", "cri.*"], exclude=["*.tests", "*.tests.*", "*__pycache__*"]),
    package_data={"cri": ["**/*.xml", "**/*.script", "**/*.mod", "**/*.dll", "**/*.so*", "**/*.dylib", "**/*.h"]},
    install_requires=["numpy", "transforms3d"]
)