from glob import glob
from setuptools import find_packages, setup

setup(
    name='sentry_decision',
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/sentry_decision']),
        ('share/sentry_decision', ['package.xml', 'README.md', 'SIMULATION_LOCAL.md']),
        ('share/sentry_decision/docs', glob('docs/*')),
        ('share/sentry_decision/tools', glob('tools/*.py')),
        ('share/sentry_decision/config', glob('config/*.yaml')),
        ('share/sentry_decision/launch', glob('launch/*.launch.py')),
        ('share/sentry_decision/behavior_trees', glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='SCNU Vanguard',
    maintainer_email='dev@example.com',
    description='Configurable sentry decision tree with Nav2 and velocity arbitration.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={'console_scripts': [
        'decision_node = sentry_decision.node:main',
        'velocity_gate = sentry_decision.velocity_gate:main',
        'legacy_adapter = sentry_decision.legacy_adapter:main',
        'simulation_enemy = sentry_decision.simulation_enemy:main',
        'simulation_localization = sentry_decision.simulation_localization:main',
    ]},
)
