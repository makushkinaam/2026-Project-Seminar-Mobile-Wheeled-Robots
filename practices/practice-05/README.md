# Результат выполнения практической работы 5

Для выполнения задания был создан пакет practice05 для запуска TurtleBot3 в Webots

## Сборка

1. Зайти в папку проекта

2. Запустить контейнер
```bash
HOST_XAUTHORITY="$XAUTHORITY" docker compose --env-file .env --env-file .env.local -f docker-compose.yaml -f docker-compose.gpu.yaml -f docker-compose.webots-mac.yaml up -d
```

3. Запустить в нем zsh
```bash
HOST_XAUTHORITY="$XAUTHORITY" docker compose --env-file .env --env-file .env.local -f docker-compose.yaml -f docker-compose.gpu.yaml -f docker-compose.webots-mac.yaml exec -it ros2-base zsh
```

4. Собрать рабочее пространство
```bash
cd ~/practices_ws
colcon build --symlink-install
source install/setup.zsh
```

## Запуск симулятора и робота

В контейнере перейти в папку практики.

```zsh
cd ~/practices_ws/src/practice-05
```

Перед каждым заездом сохранить нужное значение `encoderNoise` в `practice05/worlds/my_world.wbt`, в блоке `TurtleBot3Burger`. После сборки с `--symlink-install` достаточно сохранить файл и заново запустить симуляцию. Webots и RViz открываются при каждом запуске.

**Эксперимент №1** — `encoderNoise 0`

```zsh
ros2 launch practice05 spawn_robot.launch.py run:=base_0 bags_dir:="$PWD/bags_repeat"
```

**Эксперимент №2** — `encoderNoise 0.02`

```zsh
ros2 launch practice05 spawn_robot.launch.py run:=base_002 bags_dir:="$PWD/bags_repeat"
```

**Эксперимент №3** — `encoderNoise 0.1`

```zsh
ros2 launch practice05 spawn_robot.launch.py run:=base_01 bags_dir:="$PWD/bags_repeat"
```

**Эксперимент №4** — `encoderNoise 0`

```zsh
ros2 launch practice05 spawn_robot.launch.py run:=tuned_0 bags_dir:="$PWD/bags_repeat"
```

Обычные параметры лежат в practice05/config/slam_toolbox_params.yaml, подобранные — в practice05/config/slam_toolbox_params_tuned.yaml.

В четвёртом запуске пороги добавления скана 0.2 м и 0.2 рад вместо 0.5 м и 0.5 рад. В четвёртом запуске также изменен поиск совпадений: `correlation_search_space_dimension` с 0.5 до 0.06 м, `coarse_search_angle_offset` с 0.349 до 0.01745 рад, `coarse_angle_resolution` с 0.0349 до 0.01745 рад. Усилила привязку к одометрии: `distance_variance_penalty` с 0.5 до 0.02, `angle_variance_penalty` с 1.0 до 0.03. Отключила замыкание петли. Во всех запусках разрешение 0.05 м, дальность лидара 3.5 м, базовый фрейм `base_link` и время симуляции. SLAM получает сканы напрямую из топика `/scan` драйвера Webots.

Робот стартует из (0, −2.4) и едет со скоростью 0.2 м/с и 0.0833 рад/с. В записи есть `/clock` для времени, `/tf` и `/tf_static` для поз и преобразований, `/odom` для одометрии, `/map` для карты и `/cmd_vel` для начала и конца движения. Для повторного запуска укажи другую папку записей.

Движение начинается после первой карты, когда команды готовы принимать контроллер и запись. Команда публикуется 10 раз в секунду около 311 секунд симуляции. После четырёх кругов и остановки робота подождите 5–10 секунд для обновления итоговой карты. Нажмите Ctrl+C в терминале запуска и дождись сохранения записи.

## Ноутбук

Один раз создать окружение в контейнере и установить зависимости.

```zsh
python3 -m venv --system-site-packages "$HOME/.venvs/practice05"
source "$HOME/.venvs/practice05/bin/activate"
python -m pip install 'numpy<2' pandas matplotlib Pillow PyYAML nbconvert ipykernel
```

Запуск ноутбука в контейнере.

```zsh
cd ~/practices_ws
source install/setup.zsh
source "$HOME/.venvs/practice05/bin/activate"
cd src/practice-05/analysis
python -m nbconvert --to notebook --execute --inplace slam.ipynb
```

# Результат 

[https://drive.google.com/file/d/1SASTzMCPY_KOzCbnmKfDqon3Jh7ZJ1MI/view?usp=sharing](https://drive.google.com/file/d/1SASTzMCPY_KOzCbnmKfDqon3Jh7ZJ1MI/view?usp=sharing) 
или
[https://disk.360.yandex.ru/d/KjPAwZyezNNCLg](https://disk.360.yandex.ru/d/KjPAwZyezNNCLg)