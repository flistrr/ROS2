#!/usr/bin/env python3
# Найпростіший міст ROS 2 <-> ESP32 (прошивка firmware/wifi_remote).
# Запуск:  python3 robot_bridge.py 192.168.1.57      (IP ESP32)
import sys, json, time, urllib.request
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32

ESP = sys.argv[1] if len(sys.argv) > 1 else 'robot.local'


class Bridge(Node):
    def __init__(self):
        super().__init__('robot_bridge')
        self.vx = self.vy = self.w = 0.0
        self.last = 0.0
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)       # SUBSCRIBER
        self.pub = self.create_publisher(Float32, 'battery_voltage', 10)  # PUBLISHER
        self.create_timer(0.1, self.tick)                                 # 10 разів на секунду

    def on_cmd(self, msg):              # прийшла команда з пульта
        self.vx, self.vy, self.w = msg.linear.x, msg.linear.y, msg.angular.z
        self.last = time.time()

    def tick(self):                     # відправити рух на ESP32, отримати дані
        if time.time() - self.last > 0.7:   # пульт мовчить — стоїмо
            self.vx = self.vy = self.w = 0.0
        url = f'http://{ESP}/api?vx={self.vx:.2f}&vy={self.vy:.2f}&w={self.w:.2f}&s=0.5'
        try:
            data = json.load(urllib.request.urlopen(url, timeout=0.3))
            self.pub.publish(Float32(data=float(data['vb'])))
        except Exception as e:
            self.get_logger().warn(f'ESP32 не відповідає: {e}', throttle_duration_sec=2.0)


rclpy.init()
rclpy.spin(Bridge())
