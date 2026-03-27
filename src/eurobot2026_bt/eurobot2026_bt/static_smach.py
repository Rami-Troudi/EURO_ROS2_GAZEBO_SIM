#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from enum import Enum
import smach
from std_msgs.msg import Int32
from geometry_msgs.msg import Pose2D
from ros_custom_messages.msg import MasterAcknowledgeSignal, MasterNavigationMessage, MasterResetSignal, NavigatorNavigationMessage
import signal
import time
import threading


# Try to import RPi.GPIO, but don't fail if not available (for non-Pi systems)
####neeed to change this after simulating the nav manual publisher!!!!!!!!!!!!!!!!!!!!!!!!!!!!
try:
    
    GPIO_AVAILABLE = True
    
except ImportError:
    print("Warning: RPi.GPIO not available. GPIO functionality will be disabled.")
    GPIO_AVAILABLE = False
    GPIO = None

WAIT_TIME = 0.05
BUTTON_PIN = 16



# Global variables (replace ROS1 param server)
TOTAL_PLAYING_TIME = 480
current_playing_time = 0
start_time = 0  
button_state_val = False
nav_currentX = 0
nav_currentY = 0
nav_currentAngle = 0
current_nav_state = 0  # Global variable for navigation state from topic
next_direction = True
next_target_X = 0
next_target_Y = 0
current_direction = True

# Global ROS2 objects - individual nodes
navigator_acknowledge_publisher = None
navigator_target_publisher = None
navigator_reset_publisher = None
navigator_state_subscriber = None





target_counter = 0

robot_blocked = 0

# Debounce to avoid counting the same detection repeatedly


coordinates_list = [
    (250, 200, 65, True),  #just rotate 
    (500, 800, 180, True),    # first four crates (near the cursor)
    (300, 200, 655, True),     # back to start
    (500, 1600, 180, False),   # second four crates
    (500, 1200, 180, True),   # first pantry
    (400, 1750, 0, True),     # go to cursor
    (700, 1750, 0, True),     # cursor at 10
    (1100, 1500, 90, True),   # second four crates
    (700, 1550, 90, True),   # second pantry
    (800, 1100,655, False),   # ywakhar
    (300, 200, 655, True),     # back to start
]


class TaskType(Enum):
    NORMAL_NAV = 0


    @staticmethod
    def task_handler():
        global target_counter
        global current_task
        if(target_counter > 0):
            current_task = TaskType.NORMAL_NAV

class MASTER_SMachineStates_ten(Enum):
    MASTER_SMachine_Idle_en = 0
    MASTER_SMachine_WaitForSignal_en = 1
    MASTER_SMachine_MoveOn_en = 2
    MASTER_SMachine_WaitToReach_en = 3
    MASTER_SMachine_DestinationReached_en = 4
    MASTER_SMachine_Finish_en = 7
    MASTER_SMachine_Init_en = 11

class MASTER_NavigatorStates_ten(Enum):
    MASTER_NavigatorIdle_en = 0
    MASTER_NavigatorReady_en = 1
    MASTER_NavigatorBusy_en = 2
    MASTER_NvigatorWaitToReceiveAcknowledge_en = 3
    MASTER_NavigatorReachedDest_en = 4
    MASTER_NavigatorConfirmedStop_en = 5
    MASTER_NavigatorInit_en = 6

"""class MASTER_NavigatorStates_ten(Enum):
    MASTER_NavigatorIdle_en = 0
    MASTER_NavigatorReady_en = 1
    MASTER_NavigatorBusy_en = 2
    MASTER_NavigatorWaitToReceiveAcknowledge_en = 3
    MASTER_NavigatorReachedDest_en = 4
    MASTER_NavigatorOrderSuddenStop_en = 5
    MASTER_NavigatorSuddenStop_en = 6
    MASTER_NavigatorConfirmedStop_en = 7
    MASTER_NavigatorInit_en = 8
    MASTER_NavigatorBlockageDetected_en = 9
    MASTER_NavigatorWallBlockageDetected_en = 10"""

global MASTER_SMachineCurrentState_en 
global MASTER_CurrentNavigatorState_en 
global current_task 

MASTER_SMachineCurrentState_en = MASTER_SMachineStates_ten.MASTER_SMachine_Idle_en
MASTER_CurrentNavigatorState_en = MASTER_NavigatorStates_ten.MASTER_NavigatorIdle_en
current_task = TaskType.NORMAL_NAV

#this needs to be changed after the simulation!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!
def button_state():
    return True


# Individual Publisher Nodes
class NavigatorAcknowledgePublisher(Node):
    def __init__(self):
        super().__init__('navigator_acknowledge_publisher')
        self.publisher = self.create_publisher(MasterAcknowledgeSignal, '/ros_can_interface/master_acknowledge', 10)
        print("publisher created!!!")
class NavigatorTargetPublisher(Node):
    def __init__(self):
        super().__init__('navigator_target_publisher')
        self.publisher = self.create_publisher(MasterNavigationMessage, '/ros_can_interface/master_nav', 10)

class NavigatorResetPublisher(Node):
    def __init__(self):
        super().__init__('navigator_reset_publisher')
        self.publisher = self.create_publisher(MasterResetSignal, '/ros_can_interface/master_reset', 10)

# Individual Subscriber Nodes
class NavigatorStateSubscriber(Node):
    def __init__(self):
        super().__init__('navigator_state_subscriber')
        self.subscription = self.create_subscription(
            NavigatorNavigationMessage,
            '/ros_can_interface/navigator_nav',
            nav_state_callback,
            10
        )


def nav_state_callback(msg):
    """Callback function for navigation state topic subscriber"""
    global current_nav_state, navigator_state_subscriber
    current_nav_state = msg.nav_current_state
    print("got the state")


def create_navigation_message(x, y, angle, is_forward, lin_vel=1, ang_vel=1, lin_acc=1, ang_acc=1):
    """Helper function to create MasterNavigationMessage with proper ROS2 syntax"""
    msg = MasterNavigationMessage()
    msg.nav_target_x = float(x)
    msg.nav_target_y = float(y)
    msg.nav_target_angle = float(angle)
    msg.nav_is_forward = bool(is_forward)
    msg.nav_linear_velocity_choice = int(lin_vel)
    msg.nav_angular_velocity_choice = int(ang_vel)
    msg.nav_linear_acceleration_choice = int(lin_acc)
    msg.nav_angular_acceleration_choice = int(ang_acc)
    return msg

def coordinates_generator():
    global navigator_target_publisher
    global target_counter
    global current_task
    global coordinates_list
    navigation_target = None
    if(current_task == TaskType.NORMAL_NAV):
        next_target_x = coordinates_list[target_counter][0]
        next_target_y = coordinates_list[target_counter][1]
        next_target_angle = coordinates_list[target_counter][2]
        next_direction = set_direction()
        navigation_target = create_navigation_message(next_target_x, next_target_y, next_target_angle, next_direction)
    else:
        navigator_target_publisher.get_logger().error("Error with detecting TaskType")
        return None
    return navigation_target

class Navigation:
    communication_wait_time = 0.2

    @staticmethod
    def acknowledge_order():
        global navigator_acknowledge_publisher
        acknowlegeSignal = MasterAcknowledgeSignal()
        acknowlegeSignal.master_acknowledge_signal = True
        navigator_acknowledge_publisher.publisher.publish(acknowlegeSignal)

    @staticmethod
    def target_order(navigation_target):
        global navigator_target_publisher
        navigator_target_publisher.publisher.publish(navigation_target)

    @staticmethod
    def init_order():
        init_status = (250.0, 200.0, 90)
        return create_navigation_message(init_status[0], init_status[1], init_status[2], True, 0, 0, 0, 0)

    @staticmethod
    def reset_order():
        global navigator_reset_publisher
        resetSignal = MasterResetSignal()
        resetSignal.master_reset_signal = True
        navigator_reset_publisher.publisher.publish(resetSignal)

def exit_handler(sig, frame):
    print('Ctrl+C pressed. Exiting...')
    rclpy.shutdown()

def Order_Finish_Stop():
    global current_playing_time, start_time, navigator_reset_publisher
    if start_time > 0:  # Only calculate if competition started
        current_playing_time = time.time() - start_time
    if current_playing_time >= TOTAL_PLAYING_TIME:
        navigator_reset_publisher.get_logger().info(f"Competition time expired: {current_playing_time:.1f}s")
        Navigation.reset_order()
def set_direction():
    global target_counter
    global robot_blocked
    global coordinates_list

    if robot_blocked:
        next_direction = not coordinates_list[target_counter + 1][3]
    else:
        next_direction = coordinates_list[target_counter][3]
    robot_blocked = False
    return next_direction

# SMACH States (updated with proper publishers parameter)
class Idle(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['Go to: Idle', 'Go to: Init'])

    def execute(self, userdata):
        global current_nav_state
        signal.signal(signal.SIGINT, exit_handler)
        Navigation.acknowledge_order()
        time.sleep(Navigation.communication_wait_time)
        # if navigator_acknowledge_publisher:
        #     navigator_acknowledge_publisher.get_logger().info(f"Idle state - current_nav_state: {current_nav_state}, waiting for state 8")
        if current_nav_state == 8:
            # if navigator_acknowledge_publisher:
            #     navigator_acknowledge_publisher.get_logger().info("Transitioning from Idle to Init!")
            return 'Go to: Init'
        else:
            return 'Go to: Idle'
        
        
class Init(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['Go to: WaitForSignal',
                                             'Go to: Init'])
    
    def execute(self, userdata):
        global MASTER_SMachineCurrentState_en
        global init_pos
        signal.signal(signal.SIGINT, exit_handler)
        init_pos = Navigation.init_order()
        Navigation.target_order(init_pos)
        time.sleep(0.5)

        if(current_nav_state  == 1):
            MASTER_CurrentNavigatorState_en = MASTER_NavigatorStates_ten.MASTER_NavigatorReady_en
            MASTER_SMachineCurrentState_en = MASTER_SMachineStates_ten.MASTER_SMachine_WaitForSignal_en
            return 'Go to: WaitForSignal'
        else:
            return 'Go to: Init' 

class WaitForSignal(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['Go to: MoveOn', 'Go to: WaitForSignal'])

    def execute(self, userdata):
        global current_nav_state
       
        signal.signal(signal.SIGINT, exit_handler)
        time.sleep(0.1)
        global button_state_val, start_time
        button_state_val = button_state()
        if button_state_val and current_nav_state == 1:
            start_time = time.time()  # Start competition timer
            time.sleep(1)
            return 'Go to: MoveOn'
        else:
            return 'Go to: WaitForSignal'

class MoveOn(smach.State):
    def __init__(self):
        smach.State.__init__(self, outcomes=['Go to: WaitToReach', 'Go to: MoveOn'])

    def execute(self, userdata):
        global current_nav_state
        signal.signal(signal.SIGINT, exit_handler)
        global current_task
        
        Order_Finish_Stop()
        
        # Debug output
        # if navigator_target_publisher:
        #     navigator_target_publisher.get_logger().info(f"MoveOn state - current_nav_state: {current_nav_state}, current_task: {current_task}")
        
        if current_nav_state in [9, 10, 7]:
            Navigation.acknowledge_order()
            time.sleep(Navigation.communication_wait_time)
        if current_task in [TaskType.NORMAL_NAV]:
            navigation_target = coordinates_generator()
        if navigation_target: # if Valid target generated sends a command to navigate
            Navigation.target_order(navigation_target)
            time.sleep(Navigation.communication_wait_time)  
        if current_nav_state == 2:
            # if navigator_target_publisher:
            #     navigator_target_publisher.get_logger().info("Transitioning to WaitToReach!")
            return 'Go to: WaitToReach'
        elif current_nav_state == 3:
            # if navigator_target_publisher:
            #     navigator_target_publisher.get_logger().info("Nav_state 3 received, acknowledging and staying in MoveOn")
            Navigation.acknowledge_order()
            time.sleep(Navigation.communication_wait_time)
            return 'Go to: MoveOn'
        
class WaitToReach(smach.State):  # starts moving here

    def __init__(self):
        smach.State.__init__(self, outcomes=[
            'Go to: DestinationReached',
            'Go to: WaitToReach',
            'Go to: BlockageDetected',
        ])

    def execute(self, userdata):
        signal.signal(signal.SIGINT, exit_handler)
        time.sleep(0.05)
        Order_Finish_Stop()
        global MASTER_SMachineCurrentState_en
        global MASTER_CurrentNavigatorState_en
        global target_counter
        global current_nav_state
        if current_nav_state == 3:
            MASTER_CurrentNavigatorState_en = MASTER_NavigatorStates_ten.MASTER_NvigatorWaitToReceiveAcknowledge_en
            MASTER_SMachineCurrentState_en = MASTER_SMachineStates_ten.MASTER_SMachine_DestinationReached_en
            return 'Go to: DestinationReached'
        elif current_nav_state == 9 or current_nav_state == 10:
            return 'Go to: BlockageDetected'
        else:
            return 'Go to: WaitToReach'

class BlockageDetected(smach.State):

    def __init__(self):
        smach.State.__init__(self, outcomes=['Go to: MoveOn', 'Go to: BlockageDetected'])

    def execute(self, userdata):
        signal.signal(signal.SIGINT, exit_handler)
        time.sleep(0.05)
        Navigation.acknowledge_order()
        time.sleep(0.2)
        global target_counter
        global robot_blocked
        robot_blocked = True
        Order_Finish_Stop()
        if target_counter >= 1:
            target_counter = target_counter - 1
            return 'Go to: MoveOn'
        else:
            navigator_acknowledge_publisher.get_logger().error("error target counter = 0")
            return 'Go to: MoveOn'

class DestinationReached(smach.State):

    def __init__(self):
        smach.State.__init__(self, outcomes=[
            'Go to: MoveOn',
            'Go to: DestinationReached',
            'Go to: Finished',
        ])

    def execute(self, userdata):
        signal.signal(signal.SIGINT, exit_handler)
        Order_Finish_Stop()
        print("IN DESTINATION REACHED STATE")
        global coordinates_list
        global MASTER_SMachineCurrentState_en
        global MASTER_CurrentNavigatorState_en
        global target_counter
        global current_task

        length_of_list = len(coordinates_list)
        Navigation.acknowledge_order()
        time.sleep(Navigation.communication_wait_time)
        time.sleep(0.05)

        if current_nav_state == 1:
            target_counter += 1
                # Robot left previous target -> reset shape debounce so revisits count immediately
            TaskType.task_handler()
            # AJOUTE CE LOG :
            navigator_acknowledge_publisher.get_logger().info(
            f"[DEBUG] DestinationReached: target_counter={target_counter}, current_task={current_task}"
                )
            if target_counter >= length_of_list:
                return 'Go to: Finished'
            else:
                return 'Go to: MoveOn'
        else:
            return 'Go to: DestinationReached'
        # FINAL DEFAULT RETURN TO PREVENT None OUTCOME

class Finished(smach.State):

    def __init__(self):
        smach.State.__init__(self, outcomes=['Go to: Finished'])

    def execute(self, userdata):
        signal.signal(signal.SIGINT, exit_handler)
        time.sleep(0.05)
        return 'Go to: Finished'


def main(args=None):
    global navigator_acknowledge_publisher, navigator_target_publisher, navigator_reset_publisher
    global navigator_state_subscriber
    
    rclpy.init(args=args)
    
    navigator_acknowledge_publisher = NavigatorAcknowledgePublisher()
    navigator_target_publisher = NavigatorTargetPublisher()
    navigator_reset_publisher = NavigatorResetPublisher()
    navigator_state_subscriber = NavigatorStateSubscriber()

    # Initialize global variables
    global current_task, MASTER_SMachineCurrentState_en, MASTER_CurrentNavigatorState_en
    current_task = TaskType.NORMAL_NAV
    MASTER_SMachineCurrentState_en = MASTER_SMachineStates_ten.MASTER_SMachine_Idle_en
    MASTER_CurrentNavigatorState_en = MASTER_NavigatorStates_ten.MASTER_NavigatorIdle_en
    
    # Create MultiThreadedExecutor
    executor = MultiThreadedExecutor()
    
    # Add all individual nodes to the executor like eurobot2025 pattern
    executor.add_node(navigator_acknowledge_publisher)
    executor.add_node(navigator_target_publisher)
    executor.add_node(navigator_reset_publisher)
    executor.add_node(navigator_state_subscriber)

    # Register signal handler for SIGINT (Ctrl+C)
    signal.signal(signal.SIGINT, exit_handler)

    # Spin the executor in a separate thread to handle callbacks
    spin_thread = threading.Thread(target=executor.spin)
    spin_thread.start()
    
    try:
        # Give some time for the spinning to start and initial messages to be processed
        time.sleep(1.0)
        
        # Create and execute state machine
        sm = smach.StateMachine(outcomes=['NavigatorReached'])
        with sm:
            smach.StateMachine.add('Idle', Idle(),
                                   transitions={'Go to: Idle': 'Idle',
                                                'Go to: Init': 'Init'})
            smach.StateMachine.add('Init', Init(),
                                   transitions={'Go to: Init': 'Init',
                                                'Go to: WaitForSignal': 'WaitForSignal'})
            smach.StateMachine.add('WaitForSignal', WaitForSignal(),
                                   transitions={'Go to: WaitForSignal': 'WaitForSignal',
                                                'Go to: MoveOn': 'MoveOn'})
            smach.StateMachine.add('MoveOn', MoveOn(),
                                   transitions={'Go to: WaitToReach': 'WaitToReach',
                                                'Go to: MoveOn': 'MoveOn'})
            smach.StateMachine.add('WaitToReach', WaitToReach(),
                                   transitions={'Go to: DestinationReached': 'DestinationReached',
                                                'Go to: WaitToReach': 'WaitToReach',
                                                'Go to: BlockageDetected': 'BlockageDetected'})
            smach.StateMachine.add('BlockageDetected', BlockageDetected(),
                                   transitions={'Go to: MoveOn': 'MoveOn',
                                                'Go to: BlockageDetected': 'BlockageDetected'})
            smach.StateMachine.add('DestinationReached', DestinationReached(),
                                   transitions={'Go to: MoveOn': 'MoveOn',
                                                'Go to: DestinationReached': 'DestinationReached',
                                                'Go to: Finished': 'Finished'})
            smach.StateMachine.add('Finished', Finished(),
                                   transitions={'Go to: Finished': 'Finished'})
        
        # Execute state machine
        outcome = sm.execute()
        
    except KeyboardInterrupt:
        print('Keyboard interrupt received. Exiting...')
        
    finally:
        # Stop spinning and cleanup
        executor.shutdown()
        spin_thread.join()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
