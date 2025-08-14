#!/usr/bin/env python3
from setuptools import setup, find_packages

setup(
    name='radiacode_ros',
    version='0.0.0',
    packages=find_packages(where='src'),
    package_dir={'': 'src'},
)
