#!/usr/bin/env python3
"""Physical GPIO e-stop publisher, stopped by default until wiring is configured."""
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy,QoSProfile
from std_msgs.msg import Bool,String
from estop_core import ReleaseGate,read_gpio

class EstopInput(Node):
    def __init__(self):
        super().__init__("hexapod_estop_input")
        self.path=self.declare_parameter("gpio_value_path","").value
        level=self.declare_parameter("released_level",-1).value
        self.gate=ReleaseGate(level if level in (0,1) else None)
        self.output=self.create_publisher(Bool,"/hexapod/estop",1)
        self.status=self.create_publisher(String,"/hexapod/estop_status",QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.02,self.tick)
    def tick(self):
        value,error=read_gpio(self.path)
        if self.gate.released_level is None:error="released_level_not_configured"
        stopped=self.gate.update(value,error is None)
        self.output.publish(Bool(data=stopped))
        self.status.publish(String(data=json.dumps({"estop":stopped,"input_valid":error is None,
            "reason":error,"gpio_value_path":self.path,"release_samples":min(5,self.gate.count)})))

def main():
    rclpy.init();node=EstopInput()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.output.publish(Bool(data=True))
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=="__main__":main()
