# Go1 Mayonez

Решение для Unitree Go1 на Ubuntu 22.04 и ROS 2 Humble. Запуск на CPU, без загрузки зависимостей во время работы.

## Сборка

```sh
docker buildx build --platform linux/amd64 --load -t go1:local .
docker run --rm --network none go1:local ping
```

Образ поддерживает команды `ping`, `T2`, `T3`, `T4` и `T5` через `/entrypoint.sh`.

## T5

Навигация использует Nav2, одометрию по лидару и IMU и карту, построенную во время движения. Цель принимается через `/navigate_to_pose`, команды публикуются в `/cmd_vel`. Преобразования: `map → odom → trunk`.

Детектор читает пять RGB-камер и публикует текущие ID `DICT_4X4_50` в `/aruco/detections`.

Загрузка образа и запуск из корня публичного симулятора на Linux:

```sh
IMAGE=registry.cookcloud.ru/mayonez/mayonez@sha256:278dd212a18ddfd7c65ae5126176da11680fef906d83451b486d518eea6abd47
docker pull "$IMAGE"
docker run --rm --pull never --network none "$IMAGE" ping
python3 run_local.py --task T5 --course-width 1.0 --headless \
  --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 \
  --participant-image "$IMAGE"
```

При проверке цель отправляет судейский клиент. Для ручного запуска открой второй терминал и войди в контейнер, имя которого напечатано после `Participant=`:

```sh
docker exec -it ИМЯ_КОНТЕЙНЕРА bash
source /opt/ros/humble/setup.bash
ros2 topic pub --once /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}}}'
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 22.7}, orientation: {w: 1.0}}}}'
```

[Отчёт T5](verification/t5/REPORT.md)

Модель и интерфейсы: [публичный симулятор](https://github.com/Urika000/go1-simulator-public) и [Unitree ROS 2](https://github.com/unitreerobotics/unitree_ros2).
