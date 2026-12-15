from setuptools import setup

package_name = 'visualize_waypoints'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Alec Dino',
    maintainer_email='157775344+dinoa7@users.noreply.github.com',
    description='Publishes the pure pursuit waypoints as RViz markers.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'visualize_waypoints_exe = visualize_waypoints.visualize_waypoints_node:main'
        ],
    },
)
