# AI-driven Shopping Cart Retrieval Robot | VENTUNO Q & ROS 2
#
# Arduino VENTUNO Q
#
# By Kutluhan Aktar

from arduino.app_bricks.web_ui import WebUI
from arduino.app_utils import *
from time import sleep


class cart_robot_interface():
    def __init__(self):
        # Declare the integrated WebUI Brick class instance to initiate the shopping cart retrieval web interface.
        self.web_ui = WebUI(assets_dir_path="/app/ros_web_interface")
    
    # Declare the main Arduino App application loop.
    def main_loop(self):
        while True:
            sleep(10)


# Define the cart_robot_interface class object.
cart_robot_interface_obj = cart_robot_interface();

# Initiate the main Arduino App application loop with the provided function, including the added Bricks.
App.run(user_loop=cart_robot_interface_obj.main_loop)
