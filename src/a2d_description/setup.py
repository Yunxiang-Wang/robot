from setuptools import find_packages, setup
import os
from glob import glob
package_name = 'a2d_description'

# 递归收集 meshes，保留子目录结构（robotiq_2f_85/visual 等）
mesh_data = []
for root, _dirs, files in os.walk('meshes'):
    if not files:
        continue
    mesh_data.append((
        os.path.join('share', package_name, root),
        [os.path.join(root, f) for f in files],
    ))

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 只挑真正要用的，避开 urdf/ 里那堆 tmp*_multicam_scene.xml
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.srdf')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),

    ]+mesh_data,
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wyx',
    maintainer_email='82608711@qq.com',
    description='TODO: Package description',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
        ],
    },
)
