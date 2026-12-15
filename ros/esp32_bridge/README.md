# esp32_bridge — керування роботом з ROS 2 через Wi-Fi

Вузол-міст між ROS 2 і ESP32 з прошивкою `firmware/wifi_remote`.
Без лідара, IMU і Raspberry Pi: лише ESP32 + Ubuntu (VirtualBox) в одній Wi-Fi-мережі.

```
teleop_twist_keyboard --/cmd_vel--> esp32_bridge --Wi-Fi--> ESP32
ros2 topic echo   <--/battery, /wheel_ticks, /wheel_rates, /esp32/log--
```

| Топік | Тип | Напрям |
|---|---|---|
| `/cmd_vel` | geometry_msgs/Twist | підписка: x — вперед, y — вліво, z — поворот проти годинникової |
| `/battery` | sensor_msgs/BatteryState | напруга, струм, ≈% |
| `/wheel_ticks` | std_msgs/Int32MultiArray | лічильники енкодерів M1..M4 |
| `/wheel_rates` | std_msgs/Int32MultiArray | імпульсів/с M1..M4 |
| `/esp32/log` | std_msgs/String | лог ESP32 |

Колеса: M1 лівий передній, M2 лівий задній, M3 правий задній, M4 правий передній.
Якщо `/cmd_vel` не приходить 0.5 с — міст шле нулі; якщо міст зник — ESP32 сам зупиняє мотори.

## 1. VirtualBox

Налаштування VM → Мережа → Адаптер 1 → **Мережевий міст (Bridged)** → Wi-Fi-адаптер ноутбука.
Ubuntu має бути в тій самій мережі, що й ESP32 (Hardware або kleban_ros).

## 2. VS Code з Windows (необов'язково)

В Ubuntu:
```bash
sudo apt install openssh-server
ip a          # IP Ubuntu
```
У VS Code на Windows: розширення **Remote - SSH** → F1 → *Remote-SSH: Connect to Host* → `user@IP`.

## 3. ROS 2 Jazzy і пульт

ROS 2 Jazzy — за офіційною інструкцією (docs.ros.org → Jazzy → Installation → Ubuntu deb packages). Потім:
```bash
sudo apt install ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions git
echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc && source ~/.bashrc
```

## 4. Збірка

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone -b test_no_grnd https://github.com/flistrr/ROS2.git
cd ~/ros2_ws
colcon build --packages-select esp32_bridge
source install/setup.bash
```
Оновлення коду: `cd ~/ros2_ws/src/ROS2 && git pull`, потім знову `colcon build ...`.

## 5. Запуск (кожне — в окремому терміналі, у кожному спершу `source ~/ros2_ws/install/setup.bash`)

```bash
# перевірити, що ESP32 видно (або IP з Serial Monitor)
ping robot.local

ros2 run esp32_bridge bridge --ros-args -p host:=robot.local
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 topic echo /battery
ros2 topic echo /wheel_rates
ros2 topic echo /esp32/log
rqt_graph
```
Якщо ESP32 роздає власну мережу kleban_ros — `host:=192.168.4.1`.

Пульт: `i` вперед, `,` назад, `j`/`l` поворот, `k` стоп; **Shift** + `J`/`L` — рух боком;
`q`/`z` — більше/менше швидкості.

Не керуй одночасно зі сторінки в браузері й з ROS — команди перебиватимуть одна одну.

## Параметри

| Параметр | За замовч. | Що |
|---|---|---|
| `host` | robot.local | адреса ESP32 |
| `max_lin` | 0.5 | м/с з `/cmd_vel`, що відповідає 100 % |
| `max_ang` | 2.0 | рад/с, що відповідає 100 % |
| `scale` | 0.6 | обмеження ШІМ (0..1) |
| `rate_hz` | 10 | частота обміну з ESP32 |

Приклад: `ros2 run esp32_bridge bridge --ros-args -p host:=192.168.1.57 -p scale:=0.4`

Поки це не справжні м/с: `/cmd_vel` переводиться у частку ШІМ. Справжні швидкості — після калібрування енкодерів.
