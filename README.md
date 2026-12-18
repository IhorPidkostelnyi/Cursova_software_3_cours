# Курсова - варіант 15


| Параметр | Значення |
| --- | --- |
| Маршрут | R01 |
| Планувальник A | A* із чотирма сусідами та манхеттенською евристикою |
| Безпечний відступ при плануванні | 0,50 м |
| Базова гранична швидкість | 0,70 м/с |
| Допуск контрольної точки | 0,20 м |
| Параметр експерименту | Гранична швидкість 0,50 / 0,70 / 0,90 м/с |

Параметри варіанта зберігаються у [variant15.yaml](src/coursework_v15/config/variant15.yaml).

## 1. Залежності

- Ubuntu 22.04 або Ubuntu 22.04 у WSL 2. У WSL для вікон Gazebo й RViz потрібен [WSLg](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps).
- [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).
- Gazebo Harmonic і зібраний робочий простір ArduPilot SITL із підтримкою ROS 2 і Gazebo. Його можна підготувати за [інструкцією ArduPilot](https://ardupilot.org/dev/docs/ros2-gazebo.html). Потрібен файл `install/setup.bash` усередині цього робочого простору. Інтерфейси ROS 2, зокрема GUIDED і LAND, звірено з лабораторною роботою №2.

Після налаштування джерел пакетів ROS 2 встановіть додаткові залежності в Ubuntu.

```bash
sudo apt update
sudo apt install git python3-colcon-common-extensions ros-humble-slam-toolbox \
    ros-humble-rviz2 python3-yaml python3-pytest
```

## 2. Клонування, складання і тести

```bash
cd ~
git clone https://github.com/IhorPidkostelnyi/Cursova_software_3_cours.git
cd Cursova_software_3_cours
```

Типове розташування зібраного робочого простору ArduPilot — `~/ardu_ws`. Якщо він розміщений в іншому каталозі, перед складанням і запуском задайте його шлях через `ARDU_WS`. Наприклад, для `~/lab2/ardu_ws` виконайте `export ARDU_WS="$HOME/lab2/ardu_ws"`. У кожному новому терміналі з нестандартним шляхом повторіть цей рядок.

```bash
source scripts/run.sh
colcon build --symlink-install --packages-select coursework_v15
PYTHONPATH=src/coursework_v15 python3 -m pytest -q
```

Модульні тести можна запускати окремо без симуляції. Усі наступні команди виконуйте з кореня курсової. Під час запуску скрипти самі підключають ROS 2, робочий простір ArduPilot і зібраний пакет курсової.

## 3. Запуск симуляції

**T1. Перевірка готовності** без зльоту. Ознака успіху — повідомлення `T1 readiness verified` і шлях до `readiness.json`.

```bash
bash scripts/run.sh --scenario T1
```

**T2. Штатний маршрут** зі зльотом, відвідуванням п’яти точок та автоматичною посадкою.

```bash
bash scripts/run.sh --scenario T2 --gui --rviz
```

Прапорець `--gui` відкриває Gazebo. Прапорець `--rviz` відкриває RViz із картою SLAM, запланованим шляхом і даними LiDAR. Налаштування представлення містяться в [coursework.rviz](src/coursework_v15/rviz/coursework.rviz).

**T3 і T4. Перевірки з перешкодами.** T3 додає блок до зльоту, T4 автоматично додає блок під час польоту. Запускайте сценарії по черзі, після завершення попереднього сеансу.

```bash
bash scripts/run.sh --scenario T3 --static 7.2 2.27 --obstacle-size 0.4 --gui --rviz
bash scripts/run.sh --scenario T4 --dynamic 6.7 1.9 --obstacle-size 0.4 --trigger-distance 2.05 --gui --rviz
```

**T5. Дослідження швидкості.** Початкові умови однакові. Для кожної швидкості повторіть відповідну команду тричі.

```bash
bash scripts/run.sh --scenario T5 --speed 0.5
bash scripts/run.sh --scenario T5 --speed 0.7
bash scripts/run.sh --scenario T5 --speed 0.9
```

## 4. Ручне додавання перешкоди під час демонстрації

1. Запустіть T2 із Gazebo й RViz. Після зльоту дочекайтеся, коли Iris почне рух за маршрутом.
2. Відкрийте другий термінал у корені курсової. Якщо використовуєте нестандартний шлях до ArduPilot, задайте тут `ARDU_WS`. Виконайте команду нижче. `--x` і `--y` задають координати в метрах у системі Gazebo. Під час захисту підставте позицію на поточному маршруті, яку вкаже викладач. Команда додасть блок, коли дрон наблизиться до цієї позиції й вона буде на активному шляху.
3. У Gazebo покажіть появу блока та зупинку, у RViz — оновлену карту й перебудований шлях. У Gazebo покажіть продовження місії, останню точку й посадку.

```bash
bash scripts/spawn_obstacle.sh --dynamic --x 6.7 --y 1.9 --size 0.4 --trigger-distance 2.05
```

Для польоту із двома блоками спочатку запустіть T3 командою з попереднього розділу. Після зльоту додайте другий блок у другому терміналі. Аргумент `--existing` задає координати першого блока.

```bash
bash scripts/spawn_obstacle.sh --dynamic --x 5.9 --y 1.4 --size 0.4 --trigger-distance 2.4 --existing 7.2 2.27
```

## 5. Зупинка

У другому терміналі з кореня курсової виконайте команду нижче. Вона запитує посадку та завершення процесів симуляції.

```bash
bash scripts/run.sh --stop
```

## 6. Журнали та результати

Скрипт створює окремий каталог `results/session_…/` для кожного запуску. Для польотів його шлях з’являється в терміналі після `Run session:`. Параметр `--output DIR` задає інший каталог для сеансів.

| Файл | Вміст |
| --- | --- |
| `session_config.json`, `readiness.json`, `session_result.json` | Параметри, перевірка готовності та код завершення сеансу. |
| `infrastructure.log`, `mission.log` | Вивід Gazebo, ROS 2 і вузла місії. |
| `<підкаталог польоту>/summary.json` | Статус, підтвердження посадки, довжина шляху, час місії й планування, розгорнуті клітини, мінімальна відстань LiDAR, кількість перебудов і похибки точок. |
| `<підкаталог польоту>/telemetry.csv` | Позиція, швидкість, команди руху та показання LiDAR. |
| `<підкаталог польоту>/events.jsonl`, `plans.json`, `checkpoints.json` | Події місії, плани та координати й похибки контрольних точок. |
| `static_obstacle.json`, `dynamic_obstacle.json` | Протоколи перешкод, доданих під час T3 або T4. При ручному додаванні шлях до окремого протоколу виводиться в другому терміналі. |

Наприкінці демонстрації відкрийте `summary.json` і `events.jsonl` зі свіжого польоту. Перевірте `success`, `landed`, п’ять значень у `checkpoint_errors_m` та `replans` для польоту з динамічною перешкодою.
