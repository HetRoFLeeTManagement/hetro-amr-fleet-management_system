from setuptools import setup
package_name = 'limo2_fleet_adapter'
setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rohith',
    maintainer_email='rohith@todo.todo',
    description='EXPERIMENTAL EasyFullControl RMF fleet adapter for limo2 (patrol + screw-jack delivery)',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'fleet_adapter = limo2_fleet_adapter.fleet_adapter:main']},
)
