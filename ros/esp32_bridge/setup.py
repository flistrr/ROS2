from setuptools import setup

package_name = 'esp32_bridge'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Nazar Kleban',
    maintainer_email='nykleban@gmail.com',
    description='ROS 2 <-> ESP32 Wi-Fi bridge',
    license='MIT',
    entry_points={
        'console_scripts': [
            'bridge = esp32_bridge.bridge:main',
        ],
    },
)
