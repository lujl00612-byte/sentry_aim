from setuptools import find_packages, setup

package_name = 'rm_web_visualizer'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/static', ['rm_web_visualizer/static/index.html']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rps',
    maintainer_email='rm@rps.local',
    description='Lightweight Web MJPEG video streamer and telemetry visualizer for RM auto-aim.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'rm_web_visualizer_node = rm_web_visualizer.web_visualizer_node:main',
        ],
    },
)
