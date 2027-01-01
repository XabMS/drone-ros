from setuptools import setup

package_name = 'drone_fcu_loader'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/s4.launch.py']),
    ],
    install_requires=['setuptools', 'pymavlink'],
    tests_require=['pytest'],   # sin esto colcon usa unittest y no encuentra los tests de pytest
    zip_safe=True,
    maintainer='Xabi',
    maintainer_email='64962381+XabMS@users.noreply.github.com',
    description='Carga y relectura en PX4 de geovalla, misión y parámetros (SR-MSN-003).',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'fcu_loader = drone_fcu_loader.fcu_loader:main',
        ],
    },
)
