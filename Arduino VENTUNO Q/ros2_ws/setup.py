from setuptools import find_packages, setup

package_name = 'cart_retrieval_pubsub'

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
    maintainer='arduino',
    maintainer_email='arduino@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'test_publisher = cart_retrieval_pubsub.test_publisher:main',
            'test_subscriber = cart_retrieval_pubsub.test_subscriber:main',
            'ei_compressed_frame = cart_retrieval_pubsub.ei_compressed_frame:main',
            'odom_int_dummy = cart_retrieval_pubsub.odom_int_dummy:main',
            'stm32_ros_bridge_pipeline = cart_retrieval_pubsub.stm32_ros_bridge_pipeline:main',
        ],
    },
)
