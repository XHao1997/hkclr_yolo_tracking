
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from hkclr_berry_nbv_data_collection.hkclr_berry_nbv_data_collection.joystick_transport import JoySignalProcessCenter

class CameraTeleopJoyProcessCenter(JoySignalProcessCenter):
    def __init__(self):
        super().__init__()
        self.linear_scale = 0.5
        self.angular_scale = 1.0

    def joy_to_twist(self, joy_msg: Joy)->Twist:
        twist = Twist()
        return twist
    
