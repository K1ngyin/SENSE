from setuptools import setup

name = 'sense_explore'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/rviz', ['rviz/sense_explore.rviz']),
    ],
    install_requires=['setuptools'],
    tests_require=['pytest'],
    entry_points={'console_scripts': ['explore = sense_explore.node:main']},
    maintainer='SENSE project',
    maintainer_email='robot@example.com',
    description='Forward arc exploration with RTAB-Map and Astra depth.',
    license='MIT',
)
