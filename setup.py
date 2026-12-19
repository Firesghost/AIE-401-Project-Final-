from glob import glob

from setuptools import find_packages, setup

package_name = 'autonomous_delivery_robot'
share = 'share/' + package_name

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        (share, ['package.xml']),
        (share + '/launch', glob('launch/*.launch.py')),
        (share + '/config', glob('config/*.yaml')),
        (share + '/maps', glob('maps/*')),
        (share + '/worlds', glob('worlds/*.sdf')),
        (share + '/models/delivery_robot', glob('models/delivery_robot/*')),
        (share + '/urdf', glob('urdf/*.urdf')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Ada Olgun, Selda Koc',
    maintainer_email='ada@example.com',
    description='S&A simulated warehouse delivery robot with Nav2 navigation.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'go_to = autonomous_delivery_robot.go_to:main',
            'delivery_manager = autonomous_delivery_robot.delivery_manager:main',
            'delivery_notifier = autonomous_delivery_robot.delivery_notifier:main',
            'deliver = autonomous_delivery_robot.deliver:main',
        ],
    },
)
