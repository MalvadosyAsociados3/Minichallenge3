# MiniChallenge 3 — Puzzlebot (Simulation + Localisation + Control)

Paquete ROS 2 (Humble) que implementa las tres partes del reto:

- **Parte 1 (Simulation)** — modelo cinemático de un robot móvil diferencial: recibe `/cmd_vel`, calcula las velocidades angulares de las ruedas (`wr`, `wl`) e integra la pose `(x, y, θ)`.
- **Parte 2 (Localisation)** — reconstruye la pose del robot a partir de `wr` y `wl` y la publica como `nav_msgs/Odometry`, junto con el TF `odom → base_footprint`.
- **Parte 3 (Control)** — dividida en dos nodos:
  - **`point_generator`** — expone los setpoints como parámetros y alimenta los waypoints uno por uno via handshake.
  - **`control`** — go-to-goal puro que atiende un solo goal a la vez. Máquina de estados `TURN → STABILIZE → MOVE → DONE_LEG`.

> Este README explica cómo correr **cada parte por separado** (útil para validar cada punto de la rúbrica). Para una demo completa con un solo `ros2 launch`, ver [DEMO.md](DEMO.md).

---

## Arquitectura

```
                          +--------------+
/cmd_vel  (Twist)  ---->  |  simulator   |  ----> /wr, /wl (Float32)
                          |  (Parte 1)   |  ----> /joint_states
                          |              |  ----> /sim_pose (debug)
                          +--------------+

/wr, /wl           ---->  | localisation |  ----> /odom (nav_msgs/Odometry)
                          |  (Parte 2)   |  ----> TF odom -> base_footprint
                          +--------------+        TF map  -> odom (estatico)

                          +----------------+
                          | point_generator|  ----> /current_goal (PoseStamped, latched)
                          |   (Parte 3a)   |  ----> /planned_path (Path, latched)
                          +----------------+  <---- /goal_reached (Empty, desde control)

/odom, /current_goal -->  |   control    |  ----> /cmd_vel (Twist)
                          |  (Parte 3b) |  ----> /goal_reached (Empty)
                          +--------------+
```

Parámetros físicos del puzzlebot:
- Radio de rueda `r = 0.05 m`
- Distancia entre ruedas `L = 0.19 m`

Modelo cinemático:
```
wr = (v + w*L/2) / r       v = r*(wr + wl) / 2
wl = (v - w*L/2) / r       w = r*(wr - wl) / L
```

---

## Instalación

```bash
cd ~/ros2_ws
colcon build --packages-select puzzlebot_sim --symlink-install
source install/setup.bash
```

En **cada terminal nueva** que abras:

```bash
source ~/ros2_ws/install/setup.bash
```

---

## Parte 1 — Simulation

### Lanzar

**Terminal 1**:
```bash
ros2 launch puzzlebot_sim sim_launch.py
```

Se abren:
- `simulator` (publicando TF de forma directa para este modo standalone).
- `robot_state_publisher` con el URDF del puzzlebot.
- `rviz2` (fixed frame `odom`).

### Demo 1 — velocidad constante, posición esperada

**Terminal 2** — envía `v = 0.1 m/s, ω = 0` durante **exactamente 10 s**, luego detiene y lee la pose:

```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.1}, angular: {z: 0.0}}" & \
PUB=$!; sleep 10; kill -INT $PUB; \
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.0}}"; \
ros2 topic echo --once /sim_pose
```

Resultado esperado: `x ≈ 1.0`, `y ≈ 0`, `θ ≈ 0`.

Verificación del modelo de ruedas con `v = 0.1, ω = 0`:
```bash
ros2 topic echo --once /wr   # data: 2.0
ros2 topic echo --once /wl   # data: 2.0
```

### Demo 2 — diferentes v y ω

Círculo (radio ≈ 0.33 m):
```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}, angular: {z: 0.45}}"
```

Giro en el sitio:
```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0}, angular: {z: 0.8}}"
```

Recta hacia atrás:
```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: -0.1}, angular: {z: 0.0}}"
```

### Demo 3 — rqt_plot (pose + ruedas)

**Terminal 3**:
```bash
ros2 run rqt_plot rqt_plot \
  /sim_pose/pose/position/x \
  /sim_pose/pose/position/y \
  /wr/data /wl/data
```

### Checklist de Parte 1

| Requisito | Evidencia |
|---|---|
| Cinemática para pose (x, y, θ) | `ros2 topic echo /sim_pose` + demo 1 |
| Cinemática para wr, wl | `ros2 topic echo /wr /wl` + fórmulas arriba |
| Velocidad constante → posición esperada | Demo 1 |
| Pose cambia en RViz | `sim_launch.py` + publicar `/cmd_vel` |
| Diferentes v y ω | Demo 2 |
| rqt_plot | Demo 3 |

---

## Parte 2 — Localisation

### Lanzar

Cierra la Parte 1 (`Ctrl+C`) y lanza:

**Terminal 1**:
```bash
ros2 launch puzzlebot_sim localisation_launch.py
```

Se abren:
- `simulator` (sin TF — ahora lo publica la localización).
- `localisation` — publica `/odom` y TF `odom → base_footprint`.
- `robot_state_publisher` + `rviz2`.

### Demo

**Terminal 2** — cualquier `cmd_vel`, por ejemplo un círculo:
```bash
ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.15}, angular: {z: 0.4}}"
```

Con `v = 0.15, ω = 0.4`: radio `R = v/ω = 0.375 m`, periodo `T = 2π/ω ≈ 15.7 s`. El círculo trazado por la flecha roja en RViz debe tener ese tamaño.

### Verificar tipo del mensaje

```bash
ros2 topic info /odom
# Type: nav_msgs/msg/Odometry
ros2 topic echo --once /odom
```

### rqt_plot (odometría + velocidades)

**Terminal 3**:
```bash
ros2 run rqt_plot rqt_plot \
  /odom/pose/pose/position/x \
  /odom/pose/pose/position/y \
  /odom/twist/twist/linear/x \
  /odom/twist/twist/angular/z \
  /wr/data /wl/data
```

### Ruedas girando por cinemática

Con `v = 0.15, ω = 0.4`:
- `wr = (0.15 + 0.4·0.19/2) / 0.05 ≈ 3.76 rad/s`
- `wl = (0.15 − 0.4·0.19/2) / 0.05 ≈ 2.24 rad/s`

```bash
ros2 topic echo --once /joint_states
# name:     [wheel_r_joint, wheel_l_joint]
# position: [phi_r, phi_l]
# velocity: [wr, wl]
```

En RViz, al acercar la cámara, la rueda derecha gira más rápido que la izquierda (ω positiva → círculo a la izquierda).

### Checklist de Parte 2

| Requisito | Evidencia |
|---|---|
| Nodo localisation implementado | `ros2 node list` → `/localisation` |
| Pose como `nav_msgs/Odometry` | `ros2 topic info /odom` |
| rqt_plot/rqt_multiplot | Comando de arriba |
| Puzzlebot simulado con URDF | URDF con `mesh` STL en el launch |
| Resultado en RViz | `localisation_launch.py` |
| STL del puzzlebot | `meshes/Puzzlebot_Jetson_Lidar_Edition_Base.stl` visible |
| Ruedas girando por cinemática | `/joint_states` + diferencia `wr ≠ wl` |

---

## Parte 3 — Control

### Lanzar

Cierra lo anterior y lanza el pipeline completo:

**Terminal 1**:
```bash
ros2 launch puzzlebot_sim control_launch.py
```

Se abren los **cuatro** nodos (`simulator`, `localisation`, `point_generator`, `control`) + `robot_state_publisher` + RViz. El generador arranca con el **cuadrado de 1 m** por defecto.

### Visualización en RViz

- Línea **verde** — `/planned_path` (trayectoria completa).
- Flecha **azul** — `/current_goal` (waypoint actual).
- Flecha **roja** — `/odom` (robot moviéndose).
- Modelo del puzzlebot con STL siguiendo al `base_footprint`.

### Cambiar trayectoria a TRIÁNGULO

```bash
ros2 launch puzzlebot_sim control_launch.py \
  params_file:=$(ros2 pkg prefix puzzlebot_sim)/share/puzzlebot_sim/config/triangle_params.yaml
```

### Cambiar trayectoria a PENTÁGONO

```bash
ros2 launch puzzlebot_sim control_launch.py \
  params_file:=$(ros2 pkg prefix puzzlebot_sim)/share/puzzlebot_sim/config/pentagon_params.yaml
```

### Cambiar trayectoria en caliente (sin relanzar)

El nodo **`point_generator`** (no el `control`) es el dueño de los waypoints. Tiene un callback que acepta updates de `waypoints_x` y `waypoints_y` en tiempo real. Ejemplo pentágono:

```bash
ros2 param set /point_generator waypoints_x "[0.8, 0.247, -0.647, -0.647, 0.247]"
ros2 param set /point_generator waypoints_y "[0.0, 0.761, 0.470, -0.470, -0.761]"
```

Al ejecutar esto con el generador ya corriendo, verás en el log:
```
[point_generator]: Trayectoria actualizada (5 waypoints, loop=True).
```

Y en RViz la línea verde cambia a pentágono.

> El orden importa: primero `wx`, luego `wy`. Entre ambos, el callback guarda el `wx` pendiente pero no reconstruye la trayectoria hasta que los tamaños coincidan.

### Otras trayectorias de ejemplo

Hexágono:
```bash
ros2 param set /point_generator waypoints_x "[0.7, 0.35, -0.35, -0.7, -0.35, 0.35]"
ros2 param set /point_generator waypoints_y "[0.0, 0.606, 0.606, 0.0, -0.606, -0.606]"
```

Zigzag:
```bash
ros2 param set /point_generator waypoints_x "[0.5, 0.5, 1.0, 1.0, 1.5, 1.5]"
ros2 param set /point_generator waypoints_y "[0.0, 0.5, 0.5, 0.0, 0.0, 0.5]"
```

### rqt_plot del seguimiento

```bash
ros2 run rqt_plot rqt_plot \
  /odom/pose/pose/position/x \
  /odom/pose/pose/position/y \
  /current_goal/pose/position/x \
  /current_goal/pose/position/y
```

### Checklist de Parte 3

| Requisito | Evidencia |
|---|---|
| Nodo control implementado | `ros2 node list` → `/control` y `/point_generator` |
| Setpoints como parámetros | `ros2 param list /point_generator` |
| Setpoints generan `cmd_vel` | `ros2 topic echo /cmd_vel` y `ros2 topic echo /current_goal` |
| Trayectoria (triángulo, cuadrado, etc.) | YAMLs `triangle_params.yaml`, `pentagon_params.yaml` |
| Seguimiento en RViz | `/planned_path` + flecha `/odom` + `/current_goal` |

---

## Estructura del paquete

```
puzzlebot_sim/
├── config/
│   ├── puzzlebot_params.yaml    # cuadrado (default)
│   ├── triangle_params.yaml
│   └── pentagon_params.yaml
├── launch/
│   ├── sim_launch.py             # Parte 1 sola
│   ├── localisation_launch.py    # Parte 1 + 2
│   ├── control_launch.py         # Parte 1 + 2 + 3
│   ├── puzzlebot_launch.py       # alias de control_launch.py
│   └── demo_launch.py            # completo + rqt_plot + rqt_graph (ver DEMO.md)
├── meshes/                       # STL del puzzlebot
├── rviz/puzzlebot_rviz.rviz
├── urdf/puzzlebot.urdf
└── puzzlebot_sim/
    ├── simulator.py
    ├── localisation.py
    ├── point_generator.py
    └── control.py
```

---

## Troubleshooting

**Veo dos robots en RViz o la línea verde en un launch que no tiene control.**
Hay procesos zombie de launches anteriores. Solución:
```bash
pkill -9 -f puzzlebot_sim
pkill -9 -f rviz2
ros2 daemon stop && ros2 daemon start
ros2 node list   # debe estar vacío antes de relanzar
```

**El robot no se detiene al hacer `Ctrl+C` del publisher de `cmd_vel`.**
El simulador integra el último `cmd_vel` recibido. Manda explícitamente un cero:
```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0}, angular: {z: 0}}"
```

**`ros2 topic list` no muestra los tópicos.**
Reinicia el daemon:
```bash
ros2 daemon stop && ros2 daemon start
```

**El control se queda en IDLE.**
Necesita al menos un `/odom` para arrancar. Verifica que `localisation` esté publicando:
```bash
ros2 topic hz /odom
```

**rqt_plot se abre pero no grafica nada.**
Pulsa el botón de refrescar tópicos o añádelos a mano. A veces se abre antes de que los publicadores estén listos.
