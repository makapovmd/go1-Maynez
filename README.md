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

Запуск из репозитория публичного симулятора:

```sh
python3 run_local.py --task T5 --course-width 1.0 --headless --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 --participant-image go1:local
```

[Отчёт T5](verification/t5/REPORT.md)

Модель и интерфейсы: [публичный симулятор](https://github.com/Urika000/go1-simulator-public) и [Unitree ROS 2](https://github.com/unitreerobotics/unitree_ros2).
