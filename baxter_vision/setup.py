import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'baxter_vision'

setup(
  name=package_name,
  version='0.1.0',
  packages=find_packages(exclude=['test']),
  data_files=[
    ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
  ],
  install_requires=['setuptools'],
  zip_safe=True,
  maintainer='Sofia Guerra',
  maintainer_email='sofiaguerraj@javeriana.edu.co',
  description='Vision para pick and place con Baxter',
  license='Apache-2.0',
  entry_points={'console_scripts': ['vision_node = baxter_vision.vision_node:main']},
)
