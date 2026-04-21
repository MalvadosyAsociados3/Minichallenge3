# Demo completa — un solo `ros2 launch`

Esta guía es para mostrar las **tres partes del MiniChallenge 3 a la vez** con un único comando. Abre RViz, rqt_plot y rqt_graph y deja todo listo para que las velocidades, la odometría y la trayectoria se vean sincronizadas en pantalla.

> Para ejecutar cada parte por separado y validar punto por punto la rúbrica, ver [README.md](README.md).

---

## Preparación

Una sola vez por sesión:

```bash
cd ~/ros2_ws
colcon build --packages-select puzzlebot_sim --symlink-install
source install/setup.bash
```

---

## Cómo correrlo

### Cuadrado de 1 m (default)

```bash
ros2 launch puzzlebot_sim demo_launch.py
```

### Triángulo equilátero de 1 m

```bash
ros2 launch puzzlebot_sim demo_launch.py \
  params_file:=$(ros2 pkg prefix puzzlebot_sim)/share/puzzlebot_sim/config/triangle_params.yaml
```

### Pentágono regular (radio 0.8 m)

```bash
ros2 launch puzzlebot_sim demo_launch.py \
  params_file:=$(ros2 pkg prefix puzzlebot_sim)/share/puzzlebot_sim/config/pentagon_params.yaml
```

### Sin herramientas rqt (launch más ligero)

```bash
ros2 launch puzzlebot_sim demo_launch.py plots:=false
```

---

## Qué se abre en pantalla

| Ventana | Qué muestra | Para qué sirve |
|---|---|---|
| **RViz2** | Puzzlebot con su STL siguiendo `base_footprint`, línea verde (`/planned_path`), flecha azul (`/current_goal`), flecha roja (`/odom`) | Visualización geométrica de las 3 partes |
| **rqt_plot** | `/odom/.../position/x`, `/odom/.../position/y`, `/wr/data`, `/wl/data` | Gráficas de pose y velocidad de ruedas en tiempo real |
| **rqt_graph** | Grafo con `/point_generator → /current_goal → /control_node → /cmd_vel → /puzzlebot_sim → /wr /wl → /localisation → /odom → /control_node → /goal_reached → /point_generator` | Demuestra la arquitectura del pipeline |
| Terminal del launch | Logs del `/point_generator`: `"Publicando WPx"`, `"WPx confirmado"`, `"Trayectoria actualizada"` | Evidencia del handshake |

Si `rqt_plot` aparece vacío, pulsa el botón **Refresh topics** (o reañade los tópicos a mano desde el `+`). El launch ya espera 3 s antes de abrirlo para que los publicadores estén arriba, pero a veces se adelanta.

---

## Cambiar la trayectoria en caliente

El nodo `point_generator` (dueño de los waypoints) escucha cambios de parámetros en vivo. Desde otra terminal, con el launch corriendo:

### Pentágono
```bash
ros2 param set /point_generator waypoints_x "[0.8, 0.247, -0.647, -0.647, 0.247]"
ros2 param set /point_generator waypoints_y "[0.0, 0.761, 0.470, -0.470, -0.761]"
```

### Hexágono (radio 0.7 m)
```bash
ros2 param set /point_generator waypoints_x "[0.7, 0.35, -0.35, -0.7, -0.35, 0.35]"
ros2 param set /point_generator waypoints_y "[0.0, 0.606, 0.606, 0.0, -0.606, -0.606]"
```

### Zigzag
```bash
ros2 param set /point_generator waypoints_x "[0.5, 0.5, 1.0, 1.0, 1.5, 1.5]"
ros2 param set /point_generator waypoints_y "[0.0, 0.5, 0.5, 0.0, 0.0, 0.5]"
```

### Segmento (ida y vuelta)
```bash
ros2 param set /point_generator waypoints_x "[1.5, 0.0]"
ros2 param set /point_generator waypoints_y "[0.0, 0.0]"
```

Al aplicar los dos `set`, en el log del launch aparece:
```
[point_generator]: Trayectoria actualizada (N waypoints, loop=True).
```

Y en RViz la línea verde cambia a la nueva forma. El robot reinicia desde el WP0.

> **Orden importa**: primero `wx`, luego `wy`. Entre los dos comandos, el callback guarda el `wx` pendiente pero no reconstruye la trayectoria hasta que los tamaños de ambas listas coincidan.

---

## Requisitos cubiertos en esta demo

Un solo launch demuestra TODO:

### Parte 1 (Simulation)
- [x] Modelo cinemático para la pose — visible en `/odom` y en RViz
- [x] Modelo cinemático para `wr`, `wl` — tópicos `/wr` y `/wl` en rqt_plot
- [x] Velocidad constante → posición esperada — cualquier segmento recto entre waypoints
- [x] Pose cambia en RViz — flecha roja y modelo siguiendo la trayectoria
- [x] Diferentes valores de v y ω — cada giro y cada avance usa valores distintos
- [x] rqt_plot — abierto automáticamente

### Parte 2 (Localisation)
- [x] Nodo localisation implementado — `/localisation` en el grafo
- [x] Pose como `nav_msgs/Odometry` — tópico `/odom`
- [x] rqt_plot/rqt_multiplot — incluye `/odom/pose/pose/position/x,y`
- [x] Puzzlebot simulado con URDF — cargado por `robot_state_publisher`
- [x] Resultado en RViz — display RobotModel
- [x] STL del puzzlebot — meshes del chasis, ruedas y caster
- [x] Ruedas girando por cinemática — `wheel_r_link` y `wheel_l_link` rotan según `/joint_states`

### Parte 3 (Control)
- [x] Nodo control implementado — `/control_node` + `/point_generator` en el grafo
- [x] Setpoints como parámetros — `waypoints_x`, `waypoints_y` en `/point_generator`
- [x] Setpoints generan `cmd_vel` — handshake `/point_generator → /current_goal → /control_node → /cmd_vel` y `/goal_reached` de vuelta
- [x] Trayectoria (triángulo, cuadrado, pentágono, etc.) — por YAML o por `param set`
- [x] Seguimiento en RViz — línea verde `/planned_path` + flecha azul `/current_goal` + flecha roja `/odom`

---

## Cerrar todo

`Ctrl+C` en la terminal donde corre el launch. Si quedan procesos zombie:

```bash
pkill -9 -f puzzlebot_sim
pkill -9 -f rviz2
pkill -9 -f rqt_plot
pkill -9 -f rqt_graph
ros2 daemon stop && ros2 daemon start
ros2 node list   # debe estar vacío
```

---

## Troubleshooting

**Veo dos puzzlebots o una línea verde sin haber lanzado el control.**
Hay procesos de launches anteriores todavía vivos. Mata todo con el bloque de arriba y vuelve a lanzar.

**`ros2 param set` dice `Set parameter successful` pero el robot sigue con el cuadrado.**
- Asegúrate de usar `/point_generator` (no `/control_node`) como nodo objetivo.
- Falta el segundo `set`. El callback solo reconstruye la trayectoria cuando los tamaños de `wx` y `wy` coinciden. Después de `set waypoints_x`, lanza `set waypoints_y` con el mismo número de elementos.

**El robot gira eternamente al inicio sin avanzar.**
`yaw_tolerance` quizá es demasiado estricto para la integración numérica. Sube un poco:
```bash
ros2 param set /control_node yaw_tolerance 0.08
```

**El robot no se mueve y `/current_goal` no aparece.**
Revisa que `/point_generator` esté corriendo:
```bash
ros2 node list            # debe incluir /point_generator
ros2 topic echo --once /current_goal
```
Si el tópico está vacío, probablemente el launch no arrancó al generador. Usa `control_launch.py` o `demo_launch.py` (no `sim_launch.py` ni `localisation_launch.py`).

**Los segmentos salen curvos en RViz.**
Revisa que `/current_goal` y `/odom` usen el mismo frame (`odom`). Si no, puede haber un TF colgando de un launch previo.

**rqt_plot se abre vacío.**
Dale al botón de refrescar, o cierra la ventana y vuelve a abrirla manualmente:
```bash
ros2 run rqt_plot rqt_plot /odom/pose/pose/position/x /odom/pose/pose/position/y /wr/data /wl/data
```
