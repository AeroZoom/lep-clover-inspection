# Автоматизированная система обследования ЛЭП (Клевер 5 / ROS 2 Jazzy / Gazebo)

## Структура проекта
- `scripts/generate_world.py` — генерация случайного полигона ЛЭП (3 опоры с синими табличками и ArUco-маркерами, 12 изоляторов разных цветов, 8 проводов без пересечений) в формате SDF и эталона `worlds/ground_truth.json`.
- `scripts/add_drone.py` — добавление модели квадрокоптера Клевер 5 с фронтальной камерой в мир симулятора.
- `scripts/mission_node.py` — узел ROS 2: автономный взлёт, облёт опор спереди и сзади без столкновений, компьютерное зрение (OpenCV HSV) для детекции опор и определения состояния изоляторов (`black` — Исправен, `brown` — Износ, `red` — Дефект), публикация данных в топик `/insulators` и возврат на старт.
- `launch/lep_sim.launch.py` — launch-файл запуска мира ЛЭП в Gazebo Sim.
- `web/server.py`, `web/index.html` — веб-интерфейс управления (`Старт`, `Стоп`, `Kill switch`), 2D-карта полигона и таблица изоляторов из `/insulators`.

## Инструкция по запуску
1. Клонируйте репозиторий:
   ```bash
   git clone https://github.com ~/lep-clover-inspection
   cd ~/lep-clover-inspection
   ```
2. Подключите окружение ROS 2 Jazzy и симулятора:
   ```bash
   source /opt/ros/jazzy/setup.bash
   source ~/clover2-dev/install/setup.bash
   ```
3. Сгенерируйте случайный мир ЛЭП и скопируйте его в пакет симулятора:
   ```bash
   python3 ~/lep-clover-inspection/scripts/generate_world.py
   python3 ~/lep-clover-inspection/scripts/add_drone.py
   cp ~/lep-clover-inspection/worlds/lep_world.sdf ~/clover2-dev/install/clover2_gz_sim/share/clover2_gz_sim/worlds/lep_world.sdf
   ```
4. Запустите мост камеры и симулятор Gazebo:
   ```bash
   ros2 run ros_gz_bridge parameter_bridge /front_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image &
   ros2 launch ~/lep-clover-inspection/launch/lep_sim.launch.py
   ```
5. В отдельных терминалах запустите веб-интерфейс и просмотр `/insulators`:
   ```bash
   python3 -u ~/lep-clover-inspection/web/server.py
   ros2 topic echo /insulators
   ```
6. Откройте в браузере `http://127.0.0.1:8085` и нажмите **«Старт»**.
