# Лабораторна №3 — ROS 2: оркестрація місій та цифровий регулятор

**Призначення:** комплект проєктних матеріалів за методичкою: `hotel_bt.cpp`, `hotel_smacc2.cpp`, `joint_p_controller.cpp`, XML дерево поведінки, Dockerfile, графіки, CSV та DOCX-звіт.

## Основні файли

- `ros2_ws/src/lab3_robot/src/hotel_bt.cpp` — логіка готельного робота на BehaviorTree.CPP.
- `ros2_ws/src/lab3_robot/trees/hotel_cleaning.xml` — дерево поведінки.
- `optional_smacc2/lab3_smacc2/src/hotel_smacc2.cpp` — окрема реалізація скінченного автомата на SMACC2.
- `ros2_ws/src/lab3_robot/src/joint_p_controller.cpp` — ROS 2 вузол дискретного P-регулятора.
- `analysis/simulate.py` — самодостатній експериментальний скрипт розрахунку затримок, CSV та графіків.
- `figures/` — числові дані та побудовані графіки.
- `ros2_control_commands.sh` — команди перемикання контролерів в окремій демонстраційній системі.

## Локальний розрахунок без ROS / Docker

```bash
python3 analysis/simulate.py --out figures
python3 -m unittest discover -s analysis -p 'test_*.py' -v
```

Залежності для графіків: `matplotlib`. Розрахунки CSV і метрик використовують лише Python standard library.

## Збирання основного ROS 2 пакета (Ubuntu 24.04, Jazzy)

Потрібні ROS 2 Jazzy, `rclcpp`, `sensor_msgs`, `ament_index_cpp`, `behaviortree_cpp` v4, `colcon`.

```bash
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 run lab3_robot hotel_bt       # пляма очищується з другої спроби, літо
ros2 run lab3_robot hotel_bt 4 winter  # очікувана невдача після 3 спроб, зима
ros2 run lab3_robot joint_p_controller --ros-args -p compensate:=true
ros2 topic echo /joint_states
```

> `hotel_bt 4 winter` завершує програму з кодом 1 за логікою відмови після трьох спроб. Це очікувана гілка сценарію, не збій компіляції.

## Docker (опційно)

```bash
docker build -t ros2-lab3 .
docker run --rm -it --network host ros2-lab3 ros2 run lab3_robot hotel_bt
```

## SMACC2

SMACC2 не входить до базових залежностей нашого Dockerfile. За офіційною інструкцією встановіть `SMACC2` у Jazzy workspace, потім скопіюйте каталог `optional_smacc2/lab3_smacc2` у `ros2_ws/src/` та зберіть відповідний пакет:

```bash
# Доступне в середовищі з уже побудованою smacc2
cp -r optional_smacc2/lab3_smacc2 ros2_ws/src/
cd ros2_ws
colcon build --packages-select lab3_smacc2
source install/setup.bash
ros2 run lab3_smacc2 hotel_smacc2
```

**Важливо:** у цій доставці не проводився нативний збір/запуск у ROS 2 Jazzy. Документовані числові результати походять із перевіреної Python-моделі з аналогічним алгоритмом. Реальна активація контролерів через CLI вимагає `controller_manager` і `ros2_control_demos`.

## ROS 2 controller_manager та CLI

У Jazzy демонстрація RRBot запускається окремо від створеного ROS вузла:

```bash
ros2 launch ros2_control_demo_example_1 rrbot.launch.py gui:=false
# інший термінал:
ros2 control list_controllers
ros2 control set_controller_state forward_position_controller inactive
ros2 control set_controller_state joint_trajectory_position_controller active
ros2 control list_controllers
ros2 control set_controller_state joint_trajectory_position_controller inactive
ros2 control set_controller_state forward_position_controller active
```

Якщо `joint_trajectory_position_controller` не завантажений у конфігурації демо, спочатку завантажте його як показано у офіційній документації RRBot для ROS 2 Jazzy. Параметр `gui:=false` залежить від конкретної версії демо launch file.

## Модель

- P-регулятор трактує `u=Kp e` як **задану кутову швидкість**.
- Механічне обмеження: `|v[k+1]-v[k]| <= amax*T`.
- Дискретна затримка енкодера: `x_meas[k]=x[k-n_feedback]`.
- Дискретна затримка виконавчого механізму: `u_act[k]=u_cmd[k-n_actuation]`.
- Прогнозування: `x_pred=x_meas+v_meas*(dt_actuation+dt_feedback)`.
- Корекція: `u=Kp*(x_target-x_pred)`.

У наданій методичці знак в одному з записів формули `e_comp` суперечить формулі `x_pred`: використано математично узгоджений варіант із **плюсом** усередині прогнозу.

## Джерела

- https://smacc2.robosoft.ai/tutorials/tutorial-1-first-state-machine/
- https://smacc2.robosoft.ai/tutorials/tutorial-8-events-state-reactors/
- https://www.behaviortree.dev/
- https://control.ros.org/jazzy/doc/ros2_control_demos/example_1/doc/userdoc.html
- https://control.ros.org/jazzy/doc/ros2_control/ros2controlcli/doc/userdoc.html
