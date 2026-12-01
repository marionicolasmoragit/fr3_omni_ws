from setuptools import setup

package_name = 'fr3_operator_ui'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='TODO',
    maintainer_email='todo@example.com',
    description='Interfaz del operador para la teleoperacion del FR3 con el Omni',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'operator_ui = fr3_operator_ui.app:main',
        ],
    },
)
