"""Міст ROS 2 <-> ESP32 (прошивка firmware/wifi_remote) через Wi-Fi.

Subscriber:  /cmd_vel      geometry_msgs/Twist   -> рух робота
Publishers:  /battery      sensor_msgs/BatteryState  (напруга, струм)
             /wheel_ticks  std_msgs/Int32MultiArray  (лічильники енкодерів M1..M4)
             /wheel_rates  std_msgs/Int32MultiArray  (імпульсів/с M1..M4)
             /esp32/log    std_msgs/String           (лог ESP32)

Порядок коліс: M1 лівий передній, M2 лівий задній, M3 правий задній, M4 правий передній.
Напрямки як у ROS (REP-103): linear.x — вперед, linear.y — вліво, angular.z — проти годинникової.
Поки без калібрування: швидкість переводиться у частку ШІМ (max_lin / max_ang = «повний хід»).

Запуск:  ros2 run esp32_bridge bridge --ros-args -p host:=robot.local
"""
import json
import threading
import time
import urllib.request

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Int32MultiArray, String


def clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


class Esp32Bridge(Node):
    def __init__(self):
        super().__init__('esp32_bridge')
        self.host = self.declare_parameter('host', 'robot.local').value
        self.rate_hz = float(self.declare_parameter('rate_hz', 10.0).value)
        self.max_lin = float(self.declare_parameter('max_lin', 0.5).value)   # м/с -> 100 %
        self.max_ang = float(self.declare_parameter('max_ang', 2.0).value)   # рад/с -> 100 %
        self.scale = float(self.declare_parameter('scale', 0.6).value)       # обмеження ШІМ 0..1
        self.cmd_timeout = float(self.declare_parameter('cmd_timeout', 0.5).value)

        self.lock = threading.Lock()
        self.cmd = (0.0, 0.0, 0.0)
        self.cmd_time = 0.0

        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.pub_bat = self.create_publisher(BatteryState, 'battery', 10)
        self.pub_ticks = self.create_publisher(Int32MultiArray, 'wheel_ticks', 10)
        self.pub_rates = self.create_publisher(Int32MultiArray, 'wheel_rates', 10)
        self.pub_log = self.create_publisher(String, 'esp32/log', 50)

        self.boot = None
        self.since = 0
        self.online = None
        self.running = True
        self.thread = threading.Thread(target=self.loop, daemon=True)
        self.thread.start()
        self.get_logger().info(f'Міст до ESP32 http://{self.host}/  ({self.rate_hz:.0f} Гц)')

    def on_cmd(self, msg: Twist):
        with self.lock:
            self.cmd = (msg.linear.x, msg.linear.y, msg.angular.z)
            self.cmd_time = time.monotonic()

    def loop(self):
        period = 1.0 / self.rate_hz
        while self.running and rclpy.ok():
            t0 = time.monotonic()
            with self.lock:
                vx, vy, wz = self.cmd
                if t0 - self.cmd_time > self.cmd_timeout:   # немає /cmd_vel — стоїмо
                    vx = vy = wz = 0.0
            url = (f'http://{self.host}/api?vx={clamp(vx / self.max_lin):.3f}'
                   f'&vy={clamp(vy / self.max_lin):.3f}&w={clamp(wz / self.max_ang):.3f}'
                   f'&s={clamp(self.scale, 0.0, 1.0):.2f}&since={self.since}')
            try:
                with urllib.request.urlopen(url, timeout=0.4) as r:
                    self.handle(json.loads(r.read().decode('utf-8')))
                if self.online is not True:
                    self.get_logger().info('ESP32 на зв\'язку')
                self.online = True
            except Exception as e:  # noqa: BLE001 — мережа може падати як завгодно
                if self.online is not False:
                    self.get_logger().warn(f'Немає зв\'язку з ESP32 ({e}). Пробую далі…')
                self.online = False
            time.sleep(max(0.0, period - (time.monotonic() - t0)))

    def handle(self, j):
        if j['boot'] != self.boot:
            if self.boot is not None:
                self.get_logger().error(f"ESP32 ПЕРЕЗАПУСТИВСЯ, причина: {j['reason']}")
            else:
                self.get_logger().info(f"ESP32 {j['ip']}, причина старту: {j['reason']}")
            self.boot = j['boot']
            self.since = 0
        for lid, ms, text in j['lines']:
            self.since = lid
            self.pub_log.publish(String(data=f'[{ms / 1000:7.1f}] {text}'))

        b = BatteryState()
        b.header.stamp = self.get_clock().now().to_msg()
        b.voltage = float(j['vb'])
        b.current = -float(j['ia'])          # ROS: розряд — від'ємний струм
        b.percentage = clamp((j['vb'] - 6.0) / 2.4, 0.0, 1.0)   # 2S: 6.0 В = 0 %, 8.4 В = 100 % (грубо)
        b.present = True
        b.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        b.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
        b.cell_voltage = [float(j['vb']) / 2] * 2
        self.pub_bat.publish(b)
        self.pub_ticks.publish(Int32MultiArray(data=[int(v) for v in j['c']]))
        self.pub_rates.publish(Int32MultiArray(data=[int(v) for v in j['r']]))

    def destroy_node(self):
        self.running = False
        self.thread.join(timeout=1.0)
        try:   # останнім пакетом — стоп
            urllib.request.urlopen(f'http://{self.host}/api?vx=0&vy=0&w=0&s=0', timeout=0.4).read()
        except Exception:  # noqa: BLE001
            pass
        super().destroy_node()


def main():
    rclpy.init()
    node = Esp32Bridge()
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
