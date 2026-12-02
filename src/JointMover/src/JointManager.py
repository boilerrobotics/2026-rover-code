import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point32
from odrive_can.srv import AxisState
import time
from odrive_can.msg import ControlMessage, ControllerStatus
import math

class JointManager(Node):

    def __init__(self):
        super().__init__('joint_manager_node')

        self.axis_clients = []
        self.axis_state_subscribers = []
        self.axis_states = [1] * 10
        self.axis_control_publishers = []
        self.state_request_timeout = 3.0
        self.watchlist_timer = [None] * 10
        self.declare_parameter('max_arm_ang_vel', 1.0) # Max angular command for the arm in rad/s
        self.declare_parameter('e-stop', False)
        self.done = True
        self.count = 0

        self.controller_input = self.create_subscription(Point32, 'JointControllerMessage', self.controller_input_callback, 10)

        for i in range(10, 14):
            self.axis_clients.append(self.create_client(ControllerStatus, f'/odrive/axis{i}/request_axis_state'))
        for i in range(10, 14):
            self.axis_state_subscribers.append(self.create_subscription(ControllerStatus, f'/odrive/axis{i}/axis_state', lambda msg, motor=i: self.axis_state_callback(msg, motor), 10))
        for i in range(10, 14):
            self.axis_control_publishers.append(self.create_publisher(ControlMessage, f'/odrive/axis{i}/control_message', 10))

    # Callback for controller input messages, parses controller input and handles emergency stop, publishes control messages, and requests state changes
    def controller_input_callback(self, msg: Point32):
        ## Point32 message from the controller input topic guide
        # x: Arm motor (0 - 3)
        # y: Position for arm motor in degrees (0 - 360 or -1)
        # z: Change state (0 or 1)
        # Example usage:
        # msg.x = 0  # Arm motor 0
        # msg.y = 90 # Position 90 degrees
        # msg.z = 0  # No state change

        ## Notes:
        # * if y is -1, no position change is requested
        # * if z is 0, no state change is requested
        # * State change changes the state of all arm motors
        # * if both state change and position change are requested, only state change will be processed
        ## EMERGENCY STOP: msg.x = -1, other inputs will be ignored





        ## To Add: 
        # * E-stop button input to disable the controller input when pressed
        # * arm motor limits
        # * Motor velocity limits


        # if (self.e_stop is True and e-stop button not pressed):
        #     return
        # #Needs E-stop button input to be properly integrated
        # if (e-stop button pressed):
        #     if (self.e_stop is False):
        #         self.e_stop = True
        #         self.state_request_timeout = 1.0
        #         self.req_state(1)
        #         return
        #         # Should probably add a timer to prevent accidentally disabling the emergency stop for a short period
        #     else:
        #         self.e_stop = False
        #         self.state_request_timeout = 3.0
        #         return
        # else:
            # message = ControlMessage()
            # motor_position = msg.x / 360
            # message.input_pos = motor_position
            # self.publish_control_message(10, message)
    
    # Moves arm motors
    
    # Request the state of all ODrive axes
    def req_state(self, state):
        if self.fatal_error:
            return
        self.done = False
        self.get_logger().info(f"Requesting state {state} from all ODrive axes")
        for i, client in enumerate(self.axis_clients):
            if not client.service_is_ready():
                self.fatal_shutdown(f"Odrive axis {i + 10}: state service is unavailable")
                return
            req = AxisState.Request()
            req.axis_requested_state = state
            future = self.client.call_async(req)
            future.add_done_callback(lambda future, axis = i + 10: 
                                     self.check_success(future, axis))



    def check_success(self, future, axis):
        if (future.result().procedure_result == 0 or future.result().procedure_result == 1):
            self.get_logger().info(f'Result received successfully')
            if (future.result().procedure_result == 0):
                self.count += 1
            if (future.result().procedure_result == 1):
                self.watchlist_timer[axis - 10] = time.time()

        if (self.count == 10):
            self.done = True
            self.count = 0
            self.currentreq = -1
            self.get_logger().info(f"All axis states set")

    
    # Callback for axis state messages
    def axis_state_callback(self, msg, motor):
        if (self.e_stop):
            return
        axis_state = msg.axis_state
        if (axis_state != 1 and axis_state != 8):
            raise ValueError(f"Odrive axis {motor}: unexpected axis state {axis_state}")
        if (axis_state != self.axis_states[motor - 10]):
            self.watchlist_timer[motor - 10] = None
            self.axis_states[motor - 10] = axis_state
            self.count+= 1
        if (self.watchlist_timer[motor - 10] is not None and time.time() - self.watchlist_timer[motor - 10] > self.watchlist_timeout):
            raise ValueError(f"Odrive axis {motor}: watchlist timeout exceeded")
        if (self.count == 10):
            self.done = True
            self.count = 0
            self.currentreq = -1
            self.get_logger().info(f"All axis states set to {self.currentreq}")


    #Emergency stop handler
    def emergency_stop(self):
        if self.e_stop:
            self.e_stop = False
            return
        else:
            self.e_stop = True
            self.get_logger().info("Emergency stop triggered")
