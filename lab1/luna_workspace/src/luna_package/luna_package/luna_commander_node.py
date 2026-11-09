import random
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class LunaCommanderNode(Node):
    # Publishes velocity commands to move Luna around.

    def __init__(self) -> None:
        super().__init__('luna_commander')

        # One-off parameters
        self.declare_parameter('topic_name', 'cmd_vel')
        topic_name = self.get_parameter('topic_name').value

        # Continuously read parameters (can change them at runtime)
        ### ENTER CODE #########
        self.cmd_vel = self.get_parameter('cmd_vel').value

        #  Declare
        self.declare_parameter('angular_speed', 0.5)
        self.declare_parameter('linear_speed', 0.2)
        self.declare_parameter('period', 2.0)

        # Read
        self.angular_speed = self.get_parameter('angular_speed').value
        self.linear_speed = self.get_parameter('linear_speed').value
        self.period = self.get_parameter('period').value


        ########################
        # Timer uses the current value of period only at creation time
        ### ENTER CODE #########

        # Create publisher
        self.pub = self.create_publisher(Twist, topic_name, 10)

        # Create timer
        self.timer = self.create_timer(self.period, self.timer_callback)

        # What to put in Twist message to send forward/backwards with linear_speed and angular_speed

        ########################
    
    def timer_callback(self) -> None:
        # Ask again for parameter values that may have changed
        v = self.get_parameter('linear_speed').value
        w = self.get_parameter('angular_speed').value

        ### ENTER CODE ######### 
        if random.randint(0, 1):
            v = v
        else:
            v = -v

        msg = Twist(v, w)
        
        self.pub.publish(msg)

        ########################
    
def main(args=None):
    try:
        rclpy.init(args=args)
        node = LunaCommanderNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as e:
        print(e)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()