"""Verify unconfigured/bad GPIO sources never publish released; isolated ROS only."""
import argparse
import json
from pathlib import Path
import signal
import socket
import subprocess
import time
from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.qos import DurabilityPolicy,QoSProfile
from std_msgs.msg import Bool,String

def case(name,parameters,folder):
    node=rclpy.create_node("check_estop_"+name)
    states,status=[],[]
    node.create_subscription(Bool,"/hexapod/estop",lambda m:states.append(m.data),20)
    node.create_subscription(String,"/hexapod/estop_status",lambda m:status.append(json.loads(m.data)),
        QoSProfile(depth=20,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    executable=Path(get_package_prefix("hexapod_bringup"))/"lib/hexapod_bringup/estop_node.py"
    command=[str(executable),"--ros-args"]
    for key,value in parameters.items():command.extend(["-p",key+":="+str(value)])
    log=(folder/(name+".log")).open("w")
    process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT)
    try:
        deadline=time.monotonic()+10
        while len(states)<15 or not status:
            assert process.poll() is None,"E-stop node exited"
            assert time.monotonic()<deadline,"E-stop discovery timeout"
            rclpy.spin_once(node,timeout_sec=.02)
        assert all(states),"Invalid source must never publish released"
        assert all(not row["input_valid"] and row["estop"] for row in status)
        return {"passed":True,"stop_messages":len(states),"reason":status[-1]["reason"],"released_messages":0}
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=5)
        except subprocess.TimeoutExpired:process.kill();process.wait()
        log.close();node.destroy_node()

def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    if not Path("/.dockerenv").exists() or any(name!="lo" for _,name in socket.if_nameindex()):
        raise SystemExit("Requires Docker --network none")
    args.output.parent.mkdir(parents=True,exist_ok=True)
    result={"passed":False,"real_gpio_connected":False,"cases":{}}
    rclpy.init()
    try:
        for name,parameters in (("unconfigured",{}),("invalid_path",{"gpio_value_path":"/tmp/fake/value","released_level":1}),
            ("missing_gpio",{"gpio_value_path":"/sys/class/gpio/gpio9999/value","released_level":1})):
            result["cases"][name]=case(name,parameters,args.output.parent)
        result["passed"]=True
    finally:rclpy.shutdown();args.output.write_text(json.dumps(result,indent=2)+"\n")
    print(json.dumps(result,indent=2))

if __name__=="__main__":main()
