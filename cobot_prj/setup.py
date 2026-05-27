from setuptools import find_packages, setup

package_name = 'cobot_prj'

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
    maintainer='eycho',
    maintainer_email='eycho96@gmail.com',
    description='TODO: Package description',
    license='Apahe-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'all_task_service_server = cobot_prj.all_task_service_server:main',
            'central_controller1_2_cho = cobot_prj.central_controller1_2_cho:main',
            'recovery_task_once = cobot_prj.recovery_task_once:main',
            'saucing_task_once = cobot_prj.saucing_task_once:main',
            'central_controller1_1_ch = cobot_prj.central_controller1_1_ch:main',
            'all_task_service_server_1_cho = cobot_prj.all_task_service_server_1_cho:main',
            'frying_task_once = cobot_prj.frying_task_once:main',
            'seasoning_task_once = cobot_prj.seasoning_task_once:main',
            'seasoning_task_once_1 = cobot_prj.seasoning_task_once_1:main',
            'tenderizing_task_once_1 = cobot_prj.tenderizing_task_once_1:main',
            'tenderizing_task_once_1_1 = cobot_prj.tenderizing_task_once_1_1:main',
            'tenderizing_task_once_2 = cobot_prj.tenderizing_task_once_2:main',
            'tenderizing_task_once_2_1 = cobot_prj.tenderizing_task_once_2_1:main',
            'tenderizing_task_once = cobot_prj.tenderizing_task_once:main',
            'app2_1_ch = cobot_prj.app2_1_ch:main',
        ],
    },
)
