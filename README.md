# drone-ros

Software de a bordo y de misión del dron de reparto urbano de última milla, sobre ROS 2 Jazzy y PX4 v1.17.

> Proyecto de aprendizaje personal. Sigue un proceso inspirado en ARP4754A/ARP4761A, **sin certificación**.

- **Nivel de control:** CC1 (control completo: baseline y cambios con informe de problema), según el plan de configuración (DOC-09 §5).
- **Cada cambio empieza por un issue** (plantilla «Problema o cambio») y entra por pull request con CI en verde y autorrevisión.

## Contenido

| Ruta | Qué es |
| --- | --- |
| `drone_core/` | Librería C++ sin ROS: geodesia, geometría, configuración por ciudad, validación de misiones, energía y viento. Incluye `drone_validate`, `drone_energy` (radio y energía de una misión) y `drone_fcu_plan`, que imprime lo que se cargaría en PX4 |
| `drone_interfaces/` | Mensajes, servicios y acción del ICD |
| `drone_mission/` | `MissionStateMachine` y los nodos `config_manager`, `mission_manager` y `health_monitor` (vigila los nodos y ordena el regreso si `mission_manager` cae en vuelo). En DROP pide la suelta a `payload_manager`; con `simulated_drop:=true` la simula (S2) |
| `drone_payload/` | Suelta de carga: `PayloadStateMachine` (C++ puro) y el nodo `payload_manager` (acción `DropPayload`, confirmación del piloto, sensor de carga) |
| `drone_gcs_bridge/` | Puente con tierra: la confirmación de suelta del piloto llega por MAVLink (`MAV_CMD_USER_1` al componente 191, con el hash de la zona) y se reenvía a `payload_manager`; avisa al piloto por STATUSTEXT |
| `drone_fcu_loader/` | Carga en PX4 por MAVLink la geovalla, la misión y los parámetros de contención, y verifica su relectura antes de armar (SR-MSN-003). Incluye `s4.launch.py`, que arranca todos los nodos |
| `drone_fts/` | Sistema de terminación de vuelo (hito S5). `fts_core` es el código del microcontrolador: C++ sin dependencias, sin coma flotante ni memoria dinámica. `fts_sim` lo ejecuta en un proceso aparte, `drone_fts_config` genera el volumen de contingencia que se graba en él y `fts_monitor` lee su estado en el companion (solo lectura). Incluye `s5.launch.py` |
| `drone_s1_demo/` | Demostración del hito S1: despegue, estacionario y aterrizaje |
| `ops/` | Configuración por ciudad (YAML + GeoJSON): toulouse, donostia |
| `missions/` | Misiones de ejemplo |

`ops/` y `missions/` son datos que cambian el comportamiento del sistema: `config_manager` verifica su hash.
Los cambios en ellos son cambios de configuración CC1.

## Cómo se relaciona con los otros repos

- [`drone-sim`](https://github.com/XabMS/drone-sim): instala y fija las versiones de todo (`drone.repos`) y clona este repo en `ros2_ws/src/drone-ros`.
- [`drone-px4`](https://github.com/XabMS/drone-px4): fork de PX4 con `drop_guard`.
- [`drone-docs`](https://github.com/XabMS/drone-docs): documentación y requisitos.

`px4_msgs` (rama `release/1.17`) no se incluye: se compila aparte y se fija en `drone.repos` de `drone-sim`. Como esa rama no trae
`DropGuardStatus.msg` (lo añade el fork `drone-px4`), hay que copiarlo del `msg/` del fork dentro de `px4_msgs` antes de compilar
(`setup_native.sh` lo hace; el CI de este repo lo descarga del tag del fork).

## Compilar y probar

Lo normal es usar el entorno de `drone-sim` (`setup_native.sh` deja este repo clonado en `ros2_ws/src/drone-ros`).
Para compilar por libre, hace falta ROS 2 Jazzy, `px4_msgs` en el workspace, `libyaml-cpp-dev`, `nlohmann-json3-dev` y `pymavlink`
(`python3 -m pip install pymavlink`, sin clave de rosdep; solo para `drone_gcs_bridge` y `drone_fcu_loader`):

```bash
colcon build --symlink-install
colcon test --packages-select drone_core drone_mission drone_payload drone_gcs_bridge drone_fcu_loader drone_fts && colcon test-result --verbose   # 279 tests: 115 de drone_core y drone_mission + 37 de drone_payload + 52 de drone_gcs_bridge + 31 de drone_fcu_loader + 44 de drone_fts
```

Validar una ciudad y una misión sin arrancar nada:

```bash
ros2 run drone_core drone_validate ops toulouse missions tls_demo_01
```

Calcular el radio que permite una batería, con el modelo de energía (estimado, sin calibrar con el dron):

```bash
ros2 run drone_core drone_energy                                   # X500 V2 con 4S 5000 mAh y 1 kg
ros2 run drone_core drone_energy battery=118.4 empty_mass=2.23     # con 4S 8000 mAh
```

`drone_s1_demo` no tiene tests, por eso se excluye de `colcon test`.

Los paquetes se compilan con `-Werror` (`drone_core`, `drone_mission`, `drone_payload` y `drone_fts`): no debe haber avisos.

Cobertura del código del FTS, sin ROS (el CI exige el 100 % de las ramas):

```bash
cmake -S drone_fts -B /tmp/fts -DDRONE_FTS_COVERAGE=ON -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON
cmake --build /tmp/fts && /tmp/fts/drone_fts_test && gcovr -r drone_fts --filter 'drone_fts/src/' --exclude-throw-branches --branches /tmp/fts
```

## Flujo de cambios

1. Abrir un issue con la plantilla «Problema o cambio» (descripción, análisis de impacto, decisión, verificación de cierre).
2. Una rama de trabajo por cambio y una pull request contra `main`.
3. `main` está protegida: exige PR y el check `build-test` en verde; no hay push directo ni historial con merges.
4. Autorrevisión con el checklist de la PR (idealmente 48 h después de escribir el cambio).

## Licencia

Apache-2.0 (ver [`LICENSE`](LICENSE)).
