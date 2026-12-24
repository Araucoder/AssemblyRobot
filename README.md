# AssemblyRobot

Mesa de trabajo para FreeCAD 26.3 o posterior. Tiene las mismas herramientas que **Assembly**
(insertar piezas, uniones, solver, simulación, lista de materiales…) y añade lo necesario para
llevar el ensamblaje a ROS 2 y Gazebo.

## Herramientas añadidas

| Comando | Qué hace |
| --- | --- |
| Propiedades de articulaciones | Límites, esfuerzo, velocidad, amortiguamiento, fricción, motor e interfaz de mando de cada unión |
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

### Propiedades de masa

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
  launch/      display.launch.py y, con Gazebo, gazebo.launch.py
  config/      controladores de ros2_control
  rviz/
```

```bash
colcon build --packages-select <robot>_description
source install/setup.bash
ros2 launch <robot>_description display.launch.py
ros2 launch <robot>_description gazebo.launch.py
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
