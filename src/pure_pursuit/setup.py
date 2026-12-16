from setuptools import setup

package_name = 'pure_pursuit'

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
    description='Pure pursuit waypoint follower for an F1TENTH car (original coursework node).',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pure_pursuit_exe = pure_pursuit.pure_pursuit_node:main',
        ],
    },
)
