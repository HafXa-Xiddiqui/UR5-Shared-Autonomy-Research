from setuptools import setup
name='ur5_sim_exact_real_run'
setup(name=name, version='0.2.0', packages=[name],
      data_files=[('share/ament_index/resource_index/packages',['resource/'+name]), ('share/'+name,['package.xml'])],
      install_requires=['setuptools'], zip_safe=True, maintainer='Robotics Research',
      maintainer_email='example@example.org', license='Apache-2.0',
      description='Experimental original-simulation scene replay with supervised real-UR5 motion, action cancel, and replan',
      entry_points={'console_scripts':['run_original_sim_real = ur5_sim_exact_real_run.runner:main',
                                  'replan_offline = ur5_sim_exact_real_run.replan_offline:main']})
