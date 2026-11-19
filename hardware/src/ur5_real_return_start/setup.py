from setuptools import setup
package_name='ur5_real_return_start'
setup(name=package_name, version='0.1.1', packages=[package_name],
      data_files=[('share/ament_index/resource_index/packages', ['resource/'+package_name]),
                  ('share/'+package_name, ['package.xml', 'README.md'])],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='UR5 Research', maintainer_email='robotics@example.invalid',
      description='Supervised return to frozen real UR5 start pose, plan-only default',
      license='Apache-2.0',
      entry_points={'console_scripts':['return_to_start = ur5_real_return_start.main:main']})
