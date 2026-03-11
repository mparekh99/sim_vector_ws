from setuptools import find_packages, setup
import os

package_name = 'vector_pybullet_sim'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # URDF STUFF
        ('share/' + package_name + '/urdf', 
            [os.path.join('urdf', 'vector.urdf')]), 
        # MESH STUFF
        ('share/' + package_name + '/meshes', 
            [os.path.join('meshes', f) for f in os.listdir('meshes') if f.endswith('.dae')]),
        # APRIL TAG ASSETS (OBJ / MTL / PNG)
        ('share/' + package_name + '/april-tags',
            [os.path.join('april-tags', f) for f in os.listdir('april-tags')]),
        # Launch file
        ('share/' + package_name + '/launch', ['launch/sim.launch.py']),

    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mihir',
    maintainer_email='mihparekh9@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sim_node = vector_pybullet_sim.sim_node:main',
            'teleop_node = vector_pybullet_sim.teleop_node:main',
        ],
    },
)
