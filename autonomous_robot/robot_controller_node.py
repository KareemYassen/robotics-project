import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from geometry_msgs.msg import Twist

class RobotControllerNode(Node):
    def __init__(self):
        super().__init__('robot_controller_node')
        
        # Parameters for PID
        self.declare_parameter('kp', 0.005) # Proportional gain (START SMALL)
        self.declare_parameter('kd', 0.0)   # Derivative gain
        self.declare_parameter('forward_speed', 0.1) # m/s
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        
        self.kp = self.get_parameter('kp').get_parameter_value().double_value
        self.kd = self.get_parameter('kd').get_parameter_value().double_value
        self.speed = self.get_parameter('forward_speed').get_parameter_value().double_value
        topic_name = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        self.time_to_speed = {
            # 0.0: 0.1,
            # 0.5: 0.2,
            # 1.0: 0.3,
            0.0: 0.3,

            28.0: 0.15,
            39.0: 0.2,
            40.0: 0.25,           
            41.0: 0.3,
        }
        self.start_time = None
        
        # Subscriber to Error
        self.subscription = self.create_subscription(
            Float32,
            '/lane_error',
            self.error_callback,
            10)
        
        # Publisher to Robot
        self.cmd_pub = self.create_publisher(Twist, topic_name, 10)
        
        self.prev_error = 0.0
        self.get_logger().info(f'Controller Started. Managing speed {self.speed} on {topic_name}')

    def get_speed(self, current_time):
        checkpoints = sorted(self.time_to_speed.keys())
        chosen_speed = self.time_to_speed[checkpoints[0]]
    
        for t in checkpoints:
            if current_time >= t:
                chosen_speed = self.time_to_speed[t]
            else:
                # Since the list is sorted, once current_time < t, 
                # we've found our range.
                break
                
        return chosen_speed

    def init_time(self):
        if self.start_time is None:
            self.start_time = self.get_clock().now()
            self.get_logger().info(f"Timer started at: {self.start_time.nanoseconds}")

    def get_current_time(self):
        self.init_time()
        
        now = self.get_clock().now()
        duration = now - self.start_time
        
        return duration.nanoseconds / 1e9

    def error_callback(self, msg):
        current_error = msg.data
        current_error -= 0

        time = self.get_current_time()
        speed = self.get_speed(time)
        
        # PID Calculation
        # Error is pixels deviation. e.g. +100 means we are to the Right.
        # We need to turn LEFT (Positive Angular Z).
        
        p_term = self.kp * current_error
        d_term = self.kd * (current_error - self.prev_error)
        
        angular_z = p_term + d_term
        
        # Safety clamp
        angular_z = max(min(angular_z, 1.0), -1.0)

        print(f'Angular z = {angular_z}')
        
        # Create Message
        twist = Twist()
        twist.linear.x = speed
        twist.angular.z = angular_z
        
        self.cmd_pub.publish(twist)
        self.prev_error = current_error

    def stop_robot(self):
        print('executed stop robot')
        # Emergency Stop Function
        stop_msg = Twist()
        stop_msg.linear.x = 0.0
        stop_msg.angular.z = 0.0
        self.cmd_pub.publish(stop_msg)
        self.get_logger().info('SHUTDOWN: Sending Stop Command!')
        import time
        time.sleep(1.0) # Wait for network buffer to flush

def main(args=None):
    rclpy.init(args=args)
    node = RobotControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # ensuring the robot stops when we kill the node
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
