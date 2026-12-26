from setuptools import setup
from glob import glob
package_name = 'visual_guide'
setup(
    name=package_name, version='1.0.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/worlds', glob('worlds/*.sdf')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Ilya Reznikov', maintainer_email='student@example.com',
    description='Vision-based person following robot', license='Apache-2.0',
    entry_points={'console_scripts': ['follower = visual_guide.follower_node:main']},
)
