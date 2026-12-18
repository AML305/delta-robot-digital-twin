from setuptools import find_packages, setup

package_name = 'delta_bridge'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='Robot Delta maintainers',
    maintainer_email='TODO@example.org',
    description='STM32 <-> ROS 2 UART bridge for the Delta robot digital twin.',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'encoder_uart_node = delta_bridge.encoder_uart_node:main',
        ],
    },
)
