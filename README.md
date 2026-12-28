# AssemblyRobot

Mesa de trabajo para FreeCAD 26.3 o posterior. Tiene las mismas herramientas que **Assembly**
(insertar piezas, uniones, solver, simulación, lista de materiales…) y añade lo necesario para
llevar el ensamblaje a ROS 2 y Gazebo.

## Herramientas añadidas

| Comando | Qué hace |
| --- | --- |
| Preparar robot | Revisa orientación, apoyos, equilibrio y uniones, y corrige lo que se puede |
| Propiedades de articulaciones | Límites, esfuerzo, velocidad, amortiguamiento, fricción, motor e interfaz de mando de cada unión |
| Tracción diferencial | Elige las ruedas motrices de cada lado para mover el robot con `/cmd_vel` |
| Añadir sensor | LiDAR 2D, cámara, cámara de profundidad o IMU sobre la cara, arista o vértice seleccionado |
| Añadir marco | Marco con nombre, como `tool0`, sobre lo seleccionado |
| Añadir masa | Peso de un motor, una batería o una placa sin modelarlos |
| Masa y contacto de piezas | Masa real, fricción y forma de colisión de cada pieza |
| Mundos de Gazebo | Biblioteca de mundos para exportarlos junto al robot |
| Analizar robot | Masa, centro de gravedad e inercia de cada eslabón, tipo y límites de cada articulación, y avisos |
| Exportar a URDF | Paquete de ROS 2 con un único archivo `.urdf` |
| Exportar a Xacro | Paquete de ROS 2 con macros, prefijo y parámetros |

También está a mano el comando nativo *Propiedades de masa* (`Std_MassProperties`).

## Instalación

### Desde un repositorio Git

1. En FreeCAD: *Editar → Preferencias → Addon Manager → Repositorios personalizados*.
2. Añade la URL del repositorio y la rama `main`.
3. Abre *Herramientas → Addon Manager*, busca **AssemblyRobot**, instálalo y reinicia FreeCAD.

El repositorio debe llamarse `AssemblyRobot`: el Addon Manager usa ese nombre para la carpeta.

### Desde una carpeta local

El Addon Manager también acepta una carpeta, siempre que su ruta **no tenga espacios** y termine en
`AssemblyRobot`. Escribe la ruta con barras normales, por ejemplo `C:/Addons/AssemblyRobot`, y la
rama `main`. Para actualizar, vuelve a instalarlo desde el Addon Manager.

## Uso

1. Crea el ensamblaje y fija a tierra la pieza que será la base (`base_link`).
2. Une las piezas. Los tornillos y demás piezas rígidas, con unión fija o grupo rígido.
3. Asigna un material a cada pieza: sin él, FreeCAD usa 1000 kg/m³.
4. Pon los límites y los datos de los motores en *Propiedades de articulaciones*.
5. Revisa *Analizar robot* y exporta.

La posición cero del robot es la que tiene el ensamblaje al exportar.

### Uniones

| Assembly | URDF |
| --- | --- |
| Fija, grupo rígido | Mismo eslabón, o `fixed` si no se fusionan |
| De giro | `revolute` con límites, `continuous` sin ellos |
| Corredera | `prismatic` (±1 m si no tiene límites) |
| Cilíndrica | `prismatic` + giro |
| Rótula | Tres giros `continuous` |
| Engranajes, correa, cremallera, husillo | `mimic` |
| Distancia, ángulo, paralela, perpendicular | Sin equivalente: se avisa y se ignora |

URDF no admite lazos cerrados: la unión que cierra uno se ignora y aparece en los avisos.

### Robots móviles

1. El eje Z del ensamblaje es la vertical. Fija a tierra el chasis y une cada rueda con una unión de
   giro.
2. Abre *Preparar robot* y corrige lo que proponga: pone de pie un robot boca abajo, cambia la rótula
   de una esfera de apoyo por una unión fija con poca fricción y elige las ruedas motrices. También
   avisa si el robot queda inclinado o puede volcar.
3. En *Propiedades de articulaciones*, pon la velocidad real de los motores de las ruedas.
4. En *Tracción diferencial*, comprueba qué ruedas van a la izquierda y cuáles a la derecha, mirando
   hacia donde avanza el robot. El radio y la separación se miden en el modelo.

Si el robot real gira distinto de lo que indica `/odom`, pon en *Corrección de giro* el ángulo que
indica `/odom` dividido por el que ha girado.

La raíz del robot pasa a ser `base_footprint`, en el suelo y bajo el centro del eje de las ruedas.
Las ruedas motrices usan como colisión un cilindro fino en su centro, y el sentido de giro de sus articulaciones se
ajusta para que positivo sea avanzar.

Gazebo no aplica bien la fricción a las mallas. Por eso las piezas con fricción propia y sin forma de
colisión elegida se exportan con una esfera, si lo son, o con su caja envolvente.

### Sensores

Se simulan en Gazebo Sim, en un mundo con paredes para que tengan algo que detectar. Su eje X es el
frente y el Z va hacia arriba. Las cámaras llevan además un marco `<nombre>_optical_frame`.

| Sensor | Tópicos por defecto |
| --- | --- |
| LiDAR 2D | `/scan` |
| Cámara | `/camera/image_raw`, `/camera/camera_info` |
| Cámara de profundidad | `/depth_camera/image`, `/depth_image`, `/camera_info`, `/points` |
| IMU | `/imu` |

En la cámara de profundidad todos los tópicos usan el marco del sensor, no el óptico, porque es el
que corresponde a la nube de puntos de Gazebo.

### Mundos de Gazebo

En *Mundos de Gazebo* guardas tus archivos `.sdf` o `.world` en la biblioteca de la mesa. Se copian con
los modelos, mallas y texturas que usan, y la mesa avisa si falta algo. Están en
`AssemblyRobot/worlds`, dentro de la carpeta de datos de FreeCAD (botón *Abrir carpeta*), y no se
borran al actualizar la mesa. También puedes copiar allí a mano una carpeta con el mundo y sus archivos.

Al exportar para Gazebo Sim, marca en *Mundos* los que quieras incluir y elige con cuál se abre
Gazebo. Después puedes cambiar de mundo por su nombre y elegir dónde aparece el robot:

```bash
ros2 launch <robot>_description gazebo.launch.py world:=almacen x:=1.0 y:=-2.0 yaw:=1.57
```

- Lo mismo vale para `navigation.launch.py` y `moveit.launch.py`.
- Un mapa guardado solo sirve para el mundo y el punto de salida con los que se hizo.
- A la copia exportada se le añaden los sistemas de Gazebo que necesitan el robot y sus sensores.
- En Gazebo puedes montar un mundo, guardarlo con *Save world as…* y añadirlo aquí: si lleva dentro el
  robot, se quita.
- Los mundos de Gazebo Classic suelen valer, pero no sus materiales ni sus complementos.
- No se admiten mundos en Xacro: conviértelos antes con `xacro mundo.sdf.xacro > mundo.sdf`.

### Navegación autónoma

Con ruedas motrices, un LiDAR 2D y Gazebo Sim, marca *Navegación autónoma* al exportar. La huella, las
velocidades y las distancias de `config/nav2.yaml` se calculan con el modelo.

```bash
sudo apt install ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-slam-toolbox
ros2 launch <robot>_description navigation.launch.py
```

El robot aparece en un mundo de dos habitaciones y hace el mapa mientras se mueve. Envíalo a un punto
con *2D Goal Pose* en RViz. Para guardar el mapa y usarlo después:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/mapa
ros2 launch <robot>_description navigation.launch.py map:=$HOME/mapa.yaml
```

El robot tiene que ir nivelado: si queda inclinado, un LiDAR bajo ve el suelo como una pared que se
mueve con él y el mapa sale mal. *Preparar robot* avisa de ello y dice a qué distancia lo vería.

### Brazos con MoveIt 2

Con articulaciones con motor e interfaz de posición, y Gazebo Sim, marca *Planificación de brazos*.

```bash
sudo apt install ros-$ROS_DISTRO-moveit
ros2 launch <robot>_description moveit.launch.py
```

- El grupo `arm` va desde la base hasta el primer eslabón que lleva un marco, como `tool0`. Si no hay
  ninguno, hasta donde el robot se ramifica.
- Las articulaciones que quedan más allá forman el grupo `gripper`.
- Con menos de seis ejes, las metas fijan la posición de la punta pero no su orientación.
- Pon límites a los giros que tengan tope: sin ellos, MoveIt los considera sin fin.
- Con Gazebo Sim, los límites del URDF llevan 0.0001 rad o m de holgura, porque Gazebo atasca una
  articulación que descansa justo en su tope. El rango de mando es el exacto.

### Propiedades de masa

El orden de preferencia es la masa real escrita en *Masa y contacto de piezas* y, si no hay, la del
material. Las masas de *Añadir masa* se suman al eslabón de su pieza.


Los valores se obtienen con `Std_MassProperties`, eslabón a eslabón y sin redondear, y se comparan
con un cálculo directo sobre la geometría. Si no coinciden, se avisa y se usa la geometría.

A cada sólido se le pasa su ruta completa porque `Std_MassProperties` cuenta una sola vez un
`App::Part` repetido mediante enlaces cuando se mide el ensamblaje entero.

### Paquete exportado

```
<robot>_description/
  package.xml  CMakeLists.txt
  urdf/        robot en URDF o Xacro
  meshes/      STL visuales (uno por color) y de colisión
  launch/      display, gazebo, navigation y moveit, según lo elegido
  config/      controladores, puente de los sensores, Nav2, SLAM y MoveIt
  worlds/      mundos elegidos y los de prueba de sensores y navegación
  rviz/
```

```bash
colcon build --packages-select <robot>_description
source install/setup.bash
ros2 launch <robot>_description display.launch.py
ros2 launch <robot>_description gazebo.launch.py
```

Opciones de `gazebo.launch.py`: `rviz:=true` abre RViz con los sensores y `world:=<nombre o archivo>`
cambia el mundo. Un robot con ruedas se conduce con el teclado así:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true
```

Para mover el robot en Gazebo Sim hacen falta `gz_ros2_control` y `ros2_controllers`
(`sudo apt install ros-$ROS_DISTRO-gz-ros2-control ros-$ROS_DISTRO-ros2-controllers`).
Si el nombre del robot termina en `robot`, el paquete se llama `<robot>_model`: el gestor de
controladores de ROS 2 falla con rutas que contienen `robot_description`. Por lo mismo, evita ese
texto en el nombre de tu workspace.

Los controladores se generan para el robot sin prefijo. Si usas `prefix` en el Xacro, añade el mismo
prefijo a los nombres de `config/controllers.yaml`.

Gazebo Classic solo existe para ROS 2 Humble y anteriores; en Jazzy usa Gazebo Sim.

Completa el autor y la licencia en el `package.xml` exportado antes de publicarlo.

## Pruebas

```
freecad tests/run_tests.py
```

Comparan la posición de cada pieza en el robot exportado con la que calcula el solver de Assembly.

## Licencia

LGPL-2.1-or-later
