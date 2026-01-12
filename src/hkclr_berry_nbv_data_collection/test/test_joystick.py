import pytest
from hkclr_berry_nbv_data_collection.joystick_transport import  JoySignalProcessCenter, JoyTaskEnum
from sensor_msgs.msg import Joy
from geometry_msgs.msg import Twist

class TestJoySignalProcessCenter:
    def test_joy2twist_joy_signal(self):
        joy_signal_processor = JoySignalProcessCenter()
        joy_msg = Joy()
        joy_msg.axes = [0.0] * 8  # 假设有
        joy_msg.buttons = [0] * 12  # 假设有12个按钮
        joy_msg.axes[1] = 1.0  # L_UD
        joy_msg.axes[0] = 0.5  # L_LR
        joy_msg.axes[4] = -0.5  # R_UD  
        twist = joy_signal_processor.joy_to_twist(joy_msg)
        assert isinstance(twist, Twist)
        assert twist.linear.x == 0.5
        assert twist.linear.y == 1.0
        assert twist.angular.z == -0.5

