import time
import rospy
from std_msgs.msg import Bool, Int16MultiArray
FORWARD, BACKWARD = 1, -1
class SimConveyor:
    """Same calls as NiryoRosWrapper (set_conveyor, control_conveyor, unset_conveyor) plus read_ir_high()."""
    def __init__(self):
        self.pub = rospy.Publisher("/sim_conveyor/control", Int16MultiArray, queue_size=1, latch=True)
        self.pin = None
        rospy.Subscriber("/sim_conveyor/ir_pin", Bool, lambda m: setattr(self, "pin", m.data), queue_size=1)
        time.sleep(0.5)
    def set_conveyor(self):
        return 1
    def control_conveyor(self, conveyor_id, bool_control_on, speed, direction):
        self.pub.publish(Int16MultiArray(data=[1 if bool_control_on else 0, int(speed), int(direction)]))
    def unset_conveyor(self, conveyor_id):
        self.control_conveyor(conveyor_id, False, 0, FORWARD)
    def read_ir_high(self):
        return self.pin
class RealConveyor:
    """UNTESTED: thin layer over the real NiryoRosWrapper (IR sensor on DI5 as in Niryo's example)."""
    def __init__(self, robot, pin="DI5"):
        from niryo_robot_python_ros_wrapper import ConveyorDirection, PinID, PinState
        self.r, self.CD, self.PS, self.pin = robot, ConveyorDirection, PinState, getattr(PinID, pin)
    def set_conveyor(self):
        return self.r.set_conveyor()
    def control_conveyor(self, conveyor_id, bool_control_on, speed, direction):
        self.r.control_conveyor(conveyor_id, bool_control_on, speed, self.CD.FORWARD if direction >= 0 else self.CD.BACKWARD)
    def unset_conveyor(self, conveyor_id):
        self.r.unset_conveyor(conveyor_id)
    def read_ir_high(self):
        return self.r.digital_read(self.pin) == self.PS.HIGH
