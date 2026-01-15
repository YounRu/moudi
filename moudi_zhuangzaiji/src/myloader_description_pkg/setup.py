from setuptools import find_packages, setup
import os
from glob import glob


package_name = 'myloader_description_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.xacro')),
        (os.path.join('share', package_name, 'urdf', 'sensors_xacro'), glob('urdf/sensors_xacro/*.xacro')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ru',
    maintainer_email='ru@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'volume_estimation = myloader_description_pkg.volume_estimation:main',
            'volume_estimation_client = myloader_description_pkg.volume_estimation_client:main',
            'qrcode_reader_client = myloader_description_pkg.qrcode_reader_client:main',
            'qrcode_reader_server = myloader_description_pkg.qrcode_reader_server:main'
        ],
    },
)
