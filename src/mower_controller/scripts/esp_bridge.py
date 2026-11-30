#!/usr/bin/env python3

import rclpy 
from rclpy.node import Node
import time
import serial
import math
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

class EspBrdige(Node):
    def __init__(self):
        super().__init__('esp_bridge')
        
        # deklaracja parametrów
        
        self.declare_parameter('baud', 115200)
        self.declare_parameter('port', 'dev/ttyACM0')
        self.declare_parameter('cpr', 9600.0)
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('telemetry_timeout', 0.5)
        self.baud = self.get_parameter('baud').value
        self.port = self.get_parameter('port').value
        self.cpr = float(self.get_parameter('cpr').value)
        self.left_joint = self.get_parameter('left_joint').value
        self.right_joint = self.get_parameter('right_joint').value
        self.cmd_timeout = self.get_parameter('cmd_timeout').value
        self.telemetry_timeout = self.get_parameter('telemetry_timeout').value

        self.get_logger().info(f'Połączono z {self.port}')

        self.ser = serial.Serial(self.port, self.baud, timeout=0) # otwieramy port
        self.rx = b'' # szykujemy bufor
        self.prev_t_ms = None
        self.prev_n_l = 0
        self.prev_n_p = 0
        self.acc_l = 0
        self.acc_p = 0
        self.cmd_l = 0.0
        self.cmd_p = 0.0
        self.last_cmd_time = None
        self.create_subscription(Float64MultiArray, '/wheel_velocity_controller/commands', self.on_cmd, 10)

        self.create_timer(0.01, self.poll)
        self.create_timer(0.1, self.keepalive)
        self.last_rx_time = self.get_clock().now()

        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        

    def poll(self): # odbior linii
        data = self.ser.read(self.ser.in_waiting or 1)
        if not data:
            return
        self.rx += data
        while b'\n' in self.rx:
            line, self.rx = self.rx.split(b'\n', 1)
            self.handle_line(line.decode('ascii', errors='ignore').strip())


    def handle_line(self, text): # wyciagniecie info z linii
        self.get_logger().info(f'odebrano: {text}')
        parts = text.split(',')
        if len(parts) !=9 or parts[0] !='E':
            return
        try:
            t_ms = int(parts[1])
            n_l = int(parts[2])
            n_p = int(parts[3])
            w_l = float(parts[4])
            w_p = float(parts[5])
        except ValueError:
            return

        if self.prev_t_ms is None:
            d_l, d_p = 0,0
        elif t_ms < self.prev_t_ms:
            self.get_logger().warning('Esp sie zrestowalo liczymy od 0')
            d_l, d_p = n_l, n_p
        else:
            d_l, d_p = n_l - self.prev_n_l, n_p - self.prev_n_p

        self.prev_t_ms = t_ms
        self.prev_n_l = n_l
        self.prev_n_p = n_p
        self.acc_l += d_l
        self.acc_p += d_p
        self.last_rx_time = self.get_clock().now()

        js = JointState()
        js.header.stamp = self.last_rx_time.to_msg()
        js.name = [self.left_joint, self.right_joint]
        js.position = [2.0 * math.pi * self.acc_l / self.cpr,
                       2.0 * math.pi * self.acc_p / self.cpr]
        js.velocity = [w_l, w_p]
        self.js_pub.publish(js)


    def on_cmd(self,msg):
        if len(msg.data) <2:
            return
        w_l = float(msg.data[0])
        w_p = float(msg.data[1])
        if not (math.isfinite(w_l) and math.isfinite(w_p)):
            return
        self.cmd_l = w_l
        self.cmd_p = w_p
        self.last_cmd_time = self.get_clock().now()
        self.send_line(f'V,{w_l:.3f}, {w_p:.3f}')

    def send_line(self, text):
        self.ser.write((text + '\n').encode('ascii'))

    def keepalive(self):
        now = self.get_clock().now()
        fresh = (self.last_cmd_time is not None and
                 (now - self.last_cmd_time).nanoseconds * 1e-9 < self.cmd_timeout)

        if fresh:
            self.send_line(f'V,{self.cmd_l:.3f},{self.cmd_p:.3f}')
        else:
            self.send_line('V,0.000,0.000')

        silence = (now - self.last_rx_time).nanoseconds * 1e-9
        if silence > self.telemetry_timeout:
            self.get_logger().warning(f'Brak danych z ESP32 od {silence:.1f} s', throttle_duration_sec = 2.0)

def main():
    rclpy.init()
    node = EspBrdige()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
