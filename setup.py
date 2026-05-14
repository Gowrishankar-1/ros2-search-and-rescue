from setuptools import find_packages, setup

package_name = 'demonstration2'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),  ('share/' + package_name + '/launch', ['launch/start_all.launch.xml']),
    ('share/' + package_name + '/param', ['param/beacons_6.yaml']),
    ('share/' + package_name + '/rviz', ['rviz/my_layout.rviz']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gowri',
    maintainer_email='gowrishankar2001@hotmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            "my_node = demonstration2.my_node:main",
        ],
    },
)
