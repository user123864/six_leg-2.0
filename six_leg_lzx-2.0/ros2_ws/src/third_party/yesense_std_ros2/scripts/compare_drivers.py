#!/usr/bin/env python3
"""
诊断脚本：对比两个驱动发布的 nav_all 数据

由于两个驱动都发布到同名话题 /nav_all，本脚本通过订阅该话题，
按 TID 分析消息特征，找出数据差异。

用法：
    先启动 serial_splitter + 两个驱动节点，然后运行：
    python3 compare_drivers.py
"""

import sys
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

try:
    from yesense_interface.msg import NavAll
except ImportError:
    print("请先 source install/setup.bash", file=sys.stderr)
    sys.exit(1)


class DriverComparator(Node):
    def __init__(self):
        super().__init__("driver_comparator")
        self._count = 0
        self._prev_tid = -1
        self._prev_acc = None

        self.create_subscription(
            NavAll, "nav_all",
            self._cb,
            qos_profile_sensor_data,
        )
        self.get_logger().info(
            "订阅 /nav_all … 等待数据（两个驱动同时运行时可看到交替 TID）"
        )

    def _cb(self, msg: NavAll):
        self._count += 1
        tid = msg.tid.tid

        acc = (msg.acc.x, msg.acc.y, msg.acc.z)
        gyro = (msg.gyro.x, msg.gyro.y, msg.gyro.z)
        euler = (msg.euler.pitch, msg.euler.roll, msg.euler.yaw)

        tid_jump = ""
        if self._prev_tid >= 0:
            diff = tid - self._prev_tid
            if diff != 1 and diff != -(60000 - 1):
                tid_jump = f"  *** TID 跳变 Δ={diff}"

        self._prev_tid = tid

        # 打印 acc/gyro 的数量级
        import math
        acc_mag = math.sqrt(sum(v*v for v in acc))

        line = (
            f"[{self._count:5d}] tid={tid:5d}  "
            f"acc=({acc[0]:10.4f}, {acc[1]:10.4f}, {acc[2]:10.4f})  |acc|={acc_mag:8.4f}  "
            f"gyro=({gyro[0]:10.4f}, {gyro[1]:10.4f}, {gyro[2]:10.4f})  "
            f"euler=({euler[0]:8.3f}, {euler[1]:8.3f}, {euler[2]:8.3f})"
            f"{tid_jump}"
        )
        print(line, flush=True)

        # 如果加速度量级异常，高亮提醒
        if acc_mag < 1.0 or acc_mag > 50.0:
            print(f"  ^^^ 警告: 加速度量级异常 |acc|={acc_mag:.4f}，"
                  f"预期静止时约 9.8 m/s²", flush=True)


def main():
    rclpy.init()
    node = DriverComparator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
