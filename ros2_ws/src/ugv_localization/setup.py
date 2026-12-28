from setuptools import setup

name = 'ugv_localization'
setup(
    name=name,
    version='0.1.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml', 'README.md']),
        ('share/' + name + '/config', ['config/offline.yaml', 'config/adaptive.yaml']),
    ],
    install_requires=['setuptools'],
    extras_require={'test': ['pytest']},
    maintainer='nvidia',
    maintainer_email='yang-yy24@mails.tsinghua.edu.cn',
    description='Online adaptive rover odometry and offline SQLite bag evaluation',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'offline_fusion = ugv_localization.offline:main',
        'adaptive_fusion = ugv_localization.adaptive:main',
        'online_fusion = ugv_localization.node:main',
    ]},
)
