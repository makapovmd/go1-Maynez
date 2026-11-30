# Воспроизведение проверки T5

Для обычного запуска участника используйте `/entrypoint.sh T5` и публичный `run_local.py` организаторов, как описано в корневом README. Этот каталог содержит отдельный проверяющий стенд; его карта и доступ к истинной позе не используются участником и исключены из Docker-сборки.

Для полной независимой проверки нужны Docker с Linux-контейнерами, PowerShell 7, собранный образ участника и образ публичного симулятора. Из корня репозитория:

```powershell
docker buildx build --platform linux/amd64 --load --provenance=false -t go1-t5:local .
.\verification\t5\run.ps1 -ParticipantImage go1-t5:local -RunName check-course -ExpectedBodyHeight .34 -NavigationReadyTopic /go1/navigation_ready -DirectContacts -RendererThreads 6
```

Каждому повторному запуску задайте новое имя `RunName`. Стенд использует полный публичный маршрут к `(22.7, 0, yaw=0)`, до 600 секунд симуляционного времени. Как в v5, программному рендереру выделены шесть потоков CPU. Пять камер, их частоты и разрешения, lockstep и физика сохраняются. На CPU реальное время может быть значительно больше симуляционного.

`-DirectContacts` обязателен для этого комплекта: он использует прямую запись контактов, а не старый транспортный измеритель. В каталоге предоставлен проверенный `libdirect_contacts.so`; его исходник и контрольные суммы также приложены. Если библиотеку нужно пересобрать с образом симулятора:

```powershell
$evaluationDirectory = (Resolve-Path .\verification\t5).Path
docker run --rm --network none --mount "type=bind,source=$evaluationDirectory,target=/eval" --entrypoint /bin/bash registry.cookcloud.ru/go1-hackathon-remote-stage/go1-sim:v1.0 -lc 'bash /eval/direct_contacts_build.sh'
```

Запуск симулятора в `run.ps1` сохраняет штатный CLI, чтобы entrypoint симулятора подготовил Xvfb. Подстановка `gzserver` добавляет только измеритель контактов. После завершения стенд запрашивает STOP, сбрасывает буферы и сохраняет JSON-отчёт, исходные измерения, контакты и журналы в `results/`. CSV всех контактных точек может быть большим и не требуется в ZIP для сдачи.

Для длительного запуска из Windows можно использовать `start-detached.ps1` с теми же параметрами `-RunName`, `-ParticipantImage` и `-DirectContacts`. Основной статус хранится вне синхронизируемых папок, в `%LOCALAPPDATA%/Codex/T5-evaluation/RunName`; копия в `results/` обновляется по возможности.

Синтетический тест детектора: `python verification/t5/check_aruco.py` в среде с OpenCV ArUco и NumPy. Геометрический тест: `python verification/t5/baffle_check.py` с NumPy, SciPy, OpenCV и Matplotlib. Он выполняет только локальные вычисления и не подключается к ROS.

Проверка финализатора: `python verification/t5/check_finalizer.py`. Она использует временные синтетические отчёты и три исходных контактных кадра для проверки допуска завершённых испытаний и исключения прерванных. Навигация не запускается.

Текстовые входы в этом комплекте приведены к окончаниям строк LF. Контрольные суммы `instrumentation-sha256.json` и `baffle-results.json` относятся к этим каноническим файлам; нормализация строк не меняет геометрию и параметры.
