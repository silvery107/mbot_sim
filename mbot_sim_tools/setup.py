from glob import glob

from setuptools import find_packages, setup

package_name = 'mbot_sim_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/contract', glob('contract/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='silvery107',
    maintainer_email='yulunz@umich.edu',
    description='mbot_sim interface contract check, environment doctor and '
                'ground-truth evaluation',
    license='TODO: License declaration',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'mbot_sim_bench = mbot_sim_tools.bench:main',
            'mbot_sim_contract = mbot_sim_tools.contract:main',
            'mbot_sim_doctor = mbot_sim_tools.doctor:main',
            'mbot_sim_gt_eval = mbot_sim_tools.gt_eval:main',
            'mbot_sim_initial_pose = mbot_sim_tools.initial_pose:main',
            'mbot_sim_extract_contract = mbot_sim_tools.extract_contract:main',
            'mbot_sim_selftest = mbot_sim_tools.selftest:main',
        ],
    },
)
