from setuptools import find_packages, setup

package_name = 'b2w_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='adam',
    maintainer_email='adam@b2wrobotics.com',
    description='Camera source nodes for B2W patrol robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'webcam_node      = b2w_camera.webcam_node:main',
            'rtsp_camera_node = b2w_camera.rtsp_camera_node:main',
        ],
    },
)
