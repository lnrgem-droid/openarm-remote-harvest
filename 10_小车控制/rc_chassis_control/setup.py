from glob import glob
from setuptools import find_packages, setup
package_name='rc_chassis_control'
setup(name=package_name,version='0.1.0',packages=find_packages(exclude=['test']),
 data_files=[('share/ament_index/resource_index/packages',['resource/'+package_name]),
 ('share/'+package_name,['package.xml','README.md']),
 ('share/'+package_name+'/config',glob('config/*')),
 ('share/'+package_name+'/launch',glob('launch/*.launch.py'))],
 install_requires=['setuptools'],zip_safe=True,maintainer='nvidia',
 maintainer_email='nvidia@example.com',description='Calibrated RS485 remote chassis control',
 license='Proprietary',
 entry_points={'console_scripts':['rc_chassis_control = rc_chassis_control.can0_control:main',
 'rc_can1_control = rc_chassis_control.can1_control:main',
 'rc_ch7_calibrate = rc_chassis_control.ch7_calibrate:main']})
