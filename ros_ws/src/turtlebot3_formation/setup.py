from setuptools import setup

name = 'turtlebot3_formation'
setup(
    name=name, version='0.1.0', packages=[name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/' + name]),
                ('share/' + name, ['package.xml']),
                ('share/' + name + '/config', ['config/formation.yaml']),
                ('share/' + name + '/launch', ['launch/formation.launch.py'])],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [f'formation = {name}.formation:main', f'lead = {name}.lead:main']})
