from setuptools import setup
package_name='ur5_rrt_servo_relaxed'
setup(
    name=package_name, version='1.8.1', packages=[package_name],
    data_files=[('share/ament_index/resource_index/packages', ['resource/'+package_name]),
                ('share/'+package_name, ['package.xml','README.md'])],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='UR5 Research', maintainer_email='robotics@example.invalid',
    description='Mock-only optimized joint-path ranker for RRTConnect + Servo with independently validated upper TCP workspace',
    license='Apache-2.0',
    entry_points={'console_scripts':['rrt_servo_demo = ur5_rrt_servo_relaxed.main:main']},
)
