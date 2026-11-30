# Go1 Mayonez

Контейнер для заданий T1–T5 хакатона РТУ МИРЭА по Unitree Go1. Образ использует Ubuntu 22.04, ROS 2 Humble, Cyclone DDS и MuJoCo 3.3.7.

## Сборка и проверка

Из папки с Dockerfile выполните:

```sh
docker buildx build --platform linux/amd64 --load -t go1-t5:local .
docker run --rm --pull never --network none --entrypoint /entrypoint.sh go1-t5:local ping
```

Для сборки нужен интернет. Контейнер запускается без доступа к сети и GPU. Команда `ping` завершится с кодом 0 и выведет один JSON-объект:

```json
{"protocol_version":"1.0","supported_tasks":["T2","T3","T4","T5"],"self_trained_rl":true,"preferred_speed_mps":0.4}
```

## T2

`/entrypoint.sh T2` запускает узел, который читает `/lowcmd_bare` и публикует `/lowcmd` по `/clock` с периодом 10 мс симуляционного времени. Узел проверяет углы, ограничивает шаг каждой цели до 5° и проверяет переход по всем 655 парам из таблицы организаторов. Если проверка не подтверждает безопасность либо в команде есть NaN или Inf, предыдущая цель сохраняется. После 450 мс без принятой команды узел удерживает её с нулевыми `dq` и `tau`.

Из корня публичного симулятора на Linux:

```sh
python3 run_local.py --task T2 --headless --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 --participant-image go1-t5:local
```

## T3

`/entrypoint.sh T3` запускает политику и узел безопасности T2. Политика читает `/cmd_vel` и `/lowstate`, рассчитывает целевые положения суставов и публикует их в `/lowcmd_bare`. Команды в `/lowcmd` отправляет Safety Block. Заявленная скорость — 0,40 м/с.

У политики 12 параметров, обученных методом эволюционной стратегии по награде в MuJoCo. Рысь сочетается со стабилизацией курса, крена и тангажа по IMU. Конфигурации, веса, журналы и результаты лежат в [training](training/README.md).

## T4

`/entrypoint.sh T4` запускает оценку одометрии. Узел получает `/scan` и `/imu/data`, публикует `/odom` и TF `odom → trunk` с частотой 50 Гц симуляционного времени.

Лазерные сканы сопоставляются с локальной картой методом point-to-line. IMU задаёт ориентацию и позволяет учитывать наклоны корпуса и смещение лидара. Оценка доверия по остаточной ошибке и обусловленности геометрии отбрасывает ненадёжные сопоставления. Неподвижная локальная карта уменьшает дрейф на остановках.

Для плоского полигона высота в одометрии принята равной нулю. Измерения точности, ограничения и команды воспроизведения приведены в [отчёте T4](verification/t4/REPORT.md).

Из корня публичного симулятора на Linux:

```sh
python3 run_local.py --task T4 --headless --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 --participant-image go1-t5:local
```

## T5

`/entrypoint.sh T5` запускает одометрию T4, построение карты по лидару, Nav2 и распознавание меток. Цель поступает через Action `/navigate_to_pose` в системе `map`. Топик `/initialpose` привязывает начальную позу к одометрии.

Перед приёмом цели модуль стойки плавно задаёт высоту корпуса 0,34 м через публичный `/body_pose` CHAMP. После трёх секунд подъёма и 0,75 секунды стабилизации становится доступен навигационный Action.

Координатор выбирает доступные границы исследованной области и передаёт подцели в Nav2. Nav2 рассчитывает маршрут и команды `/cmd_vel`. По мере получения сканов карта обновляется. Для движения используются Planner Server, Controller Server с Regulated Pure Pursuit и BT Navigator.

Детектор обрабатывает изображения пяти камер и публикует текущие ID словаря `DICT_4X4_50` в `/aruco/detections`.

Проверки, ограничения и команды воспроизведения приведены в [отчёте T5](verification/t5/REPORT.md).

Из корня публичного симулятора на Linux:

```sh
python3 run_local.py --task T5 --course-width 1.0 --headless --sim-image registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 --participant-image go1-t5:local
```

Модель Go1, таблица пар и перечень зависимостей взяты из публичного симулятора. Сообщения `unitree_go` совпадают с версией, которую использует симулятор. [Симулятор и модель](https://github.com/Urika000/go1-simulator-public/tree/3473f086fd8a111592b4b9d822500c79f20c811a) · [Unitree ROS 2](https://github.com/unitreerobotics/unitree_ros2/tree/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88)
