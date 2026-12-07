from setuptools import find_packages, setup

package_name = 'object_detection'

setup(
    name=package_name,
    version='0.1.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Brandon Young',
    maintainer_email='brandon.young.2027@mumail.ie',
    description='RX200 Object Detection Pkg, contains nodes for object_dection (main control), GUI, and opencv_colour_and_orientation (cube detections)',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'object_detection = object_detection.object_detection_node:main',
            'cube_gui = object_detection.cube_gui_node:main', 
            'camera_cuh = object_detection.opencv_colour_and_orientation:main'

        
        ],
    },
)
