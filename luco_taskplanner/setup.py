from setuptools import find_packages, setup

package_name = 'luco_taskplanner'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robit',
    maintainer_email='robitintelligence@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'planner = luco_taskplanner.planner:main',
            'mock_arm = luco_taskplanner.mock_arm:main',   # 가짜 팔 노드 (팔 안 움직임, planner 시험용)
            'planner_bt = luco_taskplanner.planner_bt:main',   # 행동 트리(py_trees) 버전 planner. planner 와 동시에 켜지 말 것
        ],
    },
)
