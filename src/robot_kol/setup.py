from setuptools import find_packages, setup

package_name = 'robot_kol'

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
    maintainer='berkay',
    maintainer_email='ilikobaberkay@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
		'end_to_end = robot_kol.end_to_end:main',     
		'kol_koprusu = robot_kol.kol_koprusu:main', 
		'nesne_robotta_dinle = robot_kol.nesne_robotta_dinle:main',  	
        ],
    },
)
