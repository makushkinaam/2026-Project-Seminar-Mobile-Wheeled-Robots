# Результат выполнения практической работы 6

Для выполнения задания был создан пакет `practice06` для запуска TurtleBot3 в Webots и навигации по сцене варианта 08.

## Сборка

1. Зайти в папку проекта в Ubuntu.

```bash
cd ~/ProjectSem/2026-Project-Seminar-Mobile-Wheeled-Robots
```

2. Запустить контейнер.

```bash
HOST_XAUTHORITY="$XAUTHORITY" docker compose --env-file .env --env-file .env.local -f docker-compose.yaml -f docker-compose.gpu.yaml -f docker-compose.webots-mac.yaml up -d
```

3. Запустить в нём zsh.

```bash
HOST_XAUTHORITY="$XAUTHORITY" docker compose --env-file .env --env-file .env.local -f docker-compose.yaml -f docker-compose.gpu.yaml -f docker-compose.webots-mac.yaml exec -it ros2-base zsh
```

4. Собрать пакет.

```zsh
cd ~/practices_ws
source /opt/ros/jazzy/setup.zsh
colcon build --symlink-install --packages-select practice06
source install/setup.zsh
```

Нужны контейнер курса с ROS 2 Jazzy, Webots, Nav2, `nav2_rotation_shim_controller`, RViz и системные пакеты `python3-matplotlib`, `python3-pil`, `python3-yaml`. На macOS перед запуском симуляции запустите сервер Webots по инструкции курса.

## Запуск симулятора и робота

В контейнере перейти в папку практики.

```zsh
cd ~/practices_ws/src/practice-06
```

**Проверка карты и локализации**

```zsh
ros2 launch practice06 spawn_robot.launch.py
```

В RViz проверить, что сканы лидара совпадают с картой. Перед экспериментом остановить проверочный запуск через Ctrl+C.

**Один проезд с Webots и RViz**

```zsh
ros2 run practice06 experiment --runs 1 --rviz --output /tmp/practice06-demo
```

Для повторного проезда указать другой каталог в `--output`.

**Серия из пяти проездов**

```zsh
ros2 run practice06 experiment --runs 5 --mode fast --output results_repeat
```

**Построение графика для новой серии**

```zsh
ros2 run practice06 plot_results results_repeat
```

Результаты итоговой серии уже сохранены в `results`

## Настройки Nav2

- В NavFn изменён режим поиска пути (`use_astar: true`) и установлен допуск до цели 0,10 м.
- AMCL обновляет оценку после перемещения на 0,08 м или поворота на 0,07 рад. Коэффициенты шума одометрии уменьшены.
- Радиус робота в обеих картах стоимости — 0,13 м, радиус инфляции — 0,38 м.
- DWB ограничивает скорость до 0,18 м/с и 0,4 рад/с, ускорение до 0,5 м/с² и 1 рад/с². Rotation Shim разворачивает робота перед движением со скоростью до 0,4 рад/с.
- Маршрут перепланируется раз в секунду. Радиус проверки пройденных целей в дереве поведения — 0,25 м.

## Результаты серии

Проезд считался успешным, если робот прошёл все четыре точки с допуском 0,40 м за 130 с симуляции или быстрее и ни разу не столкнулся с препятствием.

![Истинные траектории пяти проездов](results/trajectories.png)

| Проезд | Итог | Столкновения | Время, с |
| --- | --- | ---: | ---: |
| run_01 | Успех | 0 | 86.78 |
| run_02 | Успех | 0 | 87.62 |
| run_03 | Успех | 0 | 87.10 |
| run_04 | Успех | 0 | 87.30 |
| run_05 | Успех | 0 | 83.84 |

| Точка | Среднее время достижения, с |
| ---: | ---: |
| 1 | 29.36 |
| 2 | 50.66 |
| 3 | 70.70 |
| 4 | 81.79 |

### Анализ

С исходным режимом NavFn маршрут не построился. После настройки планировщика и AMCL все пять итоговых проездов завершились успешно. Меньшие пороги AMCL позволяют чаще уточнять позу, а перепланирование раз в секунду позволяет чаще проверять прохождение промежуточных точек.
