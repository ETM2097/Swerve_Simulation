# RoboSense Airy — guía de integración para el rover

Conexión, configuración, drivers ROS 2, y análisis de si la **LattePanda**
te llega para hacer navegación autónoma 3D con este LiDAR.

---

## TL;DR — Plan elegido para implementación

Después del análisis (ver secciones 7.b y 7.c), el setup confirmado es la
**Opción 1: dual-PC con Pi 5 corriendo SLAM y LattePanda corriendo control,
con un M.2 viejo conectado a la LattePanda y compartido por NFS**.

Hardware disponible:
- **LattePanda 3 Delta 8 GB RAM** (eMMC 64 GB + slot M.2)
- **Raspberry Pi 5 8 GB RAM** (microSD, sin posibilidad de NVMe en HAT por ahora)
- **M.2 SSD usado** (8 años, hay que verificar SMART antes de fiarlo)
- **Cable Ethernet directo + switch GbE** entre las dos placas + Airy
- **Wi-Fi de casa** para que un PC externo pueda abrir RViz remoto

Reparto de tareas:
- **LattePanda** = control (ros2_control_node, feetech_hardware,
  hoverboard_hardware, swerve_drive_controller, teleop xpadneo, NFS server
  con la BD de RTAB-Map en el M.2).
- **Pi 5** = percepción + nav (rslidar_sdk para Airy, realsense2_camera,
  RTAB-Map RGB-D + LiDAR, Nav2). Storage de RTAB-Map vía NFS al M.2 de la
  LattePanda.
- **Dev PC** (Wi-Fi) = solo RViz para visualización. No participa en el
  control real del robot.

Configuración pendiente de hacer (mañana):
1. Verificar SMART del M.2 viejo. Si está al >50% de uso, plan B.
2. Montar M.2 en la LattePanda + NFS export.
3. Configurar IPs estáticas + chrony (sync de tiempo) + CycloneDDS multi-interfaz
   en las 3 máquinas.
4. Compilar el workspace en la Pi 5 (sólo paquetes de percepción + nav).
5. Lanzar bringup en LattePanda → drivers + RTAB-Map en Pi 5 → Nav2 → RViz remoto.

Detalles paso a paso en la **Sección 8** al final de este documento.

---

## 1. Especificaciones relevantes

| Parámetro | Valor |
|-----------|-------|
| Tipo | LiDAR 3D rotativo, 32 líneas |
| FOV horizontal | 360° |
| FOV vertical | 90° (0° a +90°, mira hacia arriba) |
| Rango | 0.2 – 25 m |
| Tasa de scan | 5 Hz (configurable hasta ~10 Hz según firmware) |
| Resolución | 1 cm |
| Salida | Ethernet UDP (paquetes binarios) |
| Tensión de alimentación | 9–32 V DC (típico 12 V) |
| Consumo | ~8 W |
| Conector eléctrico | Conector de aviación M12 / GH-1.25 según modelo |
| Peso | ~600 g |
| Driver oficial | [`rslidar_sdk`](https://github.com/RoboSense-LiDAR/rslidar_sdk) |

---

## 2. Conexionado físico

```
       ┌──────────────────────┐
       │   RoboSense Airy     │
       │                      │
       │  GND  V+  ETH+  ETH- │
       └───┬────┬───┬────┬────┘
           │    │   │    │
           │    │   ╰────╯
           │    │   par trenzado
           │    │   (8 hilos UTP, RJ45)
           │    │
           │    ╰─── +12 V regulada (mínimo 1.5 A continuos)
           │
           ╰──── GND común al "punto estrella" del robot
```

### 2.1 Alimentación

- **NO** lo conectes directamente a la batería de 36 V. Pon un **buck converter
  de 36 V → 12 V** dedicado, mínimo 2 A. Modelos buenos: LM2596 (€2, básico),
  Pololu D24V50F12 (€20, más fiable, 5 A pico).
- El consumo del Airy es ~0.7 A en régimen, pero pide picos al arrancar y al
  girar el motor del LiDAR. Sobredimensiona el buck a 2 A mínimo.
- GND del LiDAR a **tu punto estrella de masas** del robot. Mismo nodo donde
  ya conectas las negativos del 36 V y 12 V.
- **Cable de alimentación corto y grueso (≥0.75 mm²)**. Largos y finos te
  meten ripple en la lectura de retornos del LiDAR.

### 2.2 Ethernet

- **Cable Cat5e o Cat6, RJ45 a ambos lados** (un extremo va al ordenador,
  otro al LiDAR).
- Si el conector del Airy es M12 X-coded, necesitas un latiguillo M12-RJ45
  (~€10-20 en RS Components / Mouser).
- **Aislado del bus de servos y motores**: pasa el Ethernet por dentro del
  chasis lo más alejado posible de los cables de potencia. Cualquier
  EMI del PWM de los motores se mete en la trama Ethernet como pérdida
  de paquetes.
- Si tienes que cruzar cables de potencia, hazlo en ángulo de 90°.

### 2.3 Aislamiento galvánico (importante)

El LiDAR tiene su propia masa interna que llega vía la trenza Ethernet.
Si compartes ese GND con el bus de potencia (motores, batería) y hay
ruido eléctrico, se filtra a la fuente del LiDAR y a sus circuitos
internos. Recomendaciones:

- **Toroide de ferrita** alrededor del cable Ethernet, dos vueltas, cerca
  del LiDAR. Bloquea modo común.
- Si el ordenador y el LiDAR comparten masa por chasis, no es crítico.
  Si están en módulos separados (PC fuera del robot, LiDAR encima),
  considera un **switch Ethernet con aislamiento** (cualquier switch
  con transformadores en sus puertos lo cumple).

---

## 3. Configuración de red en el ordenador

El Airy sale de fábrica con:
- **IP del LiDAR**: `192.168.1.200`
- **Puerto MSOP (datos)**: `6699` UDP
- **Puerto DIFOP (config/info)**: `7788` UDP
- **IP destino esperada**: `192.168.1.102` (configurable)

### 3.1 Asigna IP estática a la interfaz del PC

Asumiendo que tu interfaz Ethernet hacia el LiDAR es `enp1s0` (cámbialo
si la tuya se llama `eth0` o `enxXX`):

```bash
# Ver qué interfaz es
ip link show

# Configuración temporal (se pierde al reiniciar)
sudo ip addr add 192.168.1.102/24 dev enp1s0
sudo ip link set enp1s0 up

# Permanente con netplan (ajusta el nombre del .yaml a tu sistema)
sudo nano /etc/netplan/01-airy-lidar.yaml
```

Contenido:

```yaml
network:
  version: 2
  renderer: networkd
  ethernets:
    enp1s0:
      addresses:
        - 192.168.1.102/24
      dhcp4: false
      dhcp6: false
```

```bash
sudo netplan apply
```

### 3.2 Verifica que ves el LiDAR en la red

```bash
ping -c 3 192.168.1.200
# Esperado: 0% packet loss

# Comprueba que llegan paquetes UDP
sudo tcpdump -i enp1s0 -n udp port 6699
# Esperado: ráfagas continuas de paquetes desde 192.168.1.200
```

Si no ves paquetes:
1. Comprueba alimentación del LiDAR (LED interno encendido).
2. Vuelve a comprobar la IP de tu interfaz.
3. Desactiva el firewall del PC: `sudo ufw disable`.
4. Si está conectado por switch, comprueba que el switch tiene tráfico.

---

## 4. Driver ROS 2

### 4.1 Instalación de `rslidar_sdk`

```bash
cd ~/tarsbot/src      # tu workspace
git clone https://github.com/RoboSense-LiDAR/rslidar_sdk.git -b dev
cd rslidar_sdk
git submodule init
git submodule update

# Dependencias de sistema
sudo apt install libpcap-dev libyaml-cpp-dev libprotobuf-dev protobuf-compiler

# Build
cd ~/tarsbot
colcon build --packages-select rslidar_sdk --cmake-args -DROS_VERSION=2
source install/setup.bash
```

### 4.2 Configuración para el Airy

Edita `~/tarsbot/src/rslidar_sdk/config/config.yaml`:

```yaml
common:
  msg_source: 1                                # 1 = lectura UDP en vivo
  send_packet_ros: false
  send_point_cloud_ros: true
  send_packet_proto: false
  send_point_cloud_proto: false
  pcap_path: ""

lidar:
  - driver:
      lidar_type: RSAIRY                       # ← clave: tipo de LiDAR
      msop_port: 6699
      difop_port: 7788
      start_angle: 0
      end_angle: 360
      min_distance: 0.2
      max_distance: 25.0
      use_lidar_clock: false                   # usa reloj del PC, no del LiDAR
      group_address: 192.168.1.200             # IP del LiDAR
      host_address: 192.168.1.102              # IP del PC
    ros:
      ros_frame_id: rslidar_frame              # ← coincide con el URDF
      ros_recv_packet_topic: /rslidar_packets
      ros_send_packet_topic: /rslidar_packets
      ros_send_point_cloud_topic: /rslidar_points
```

### 4.3 Lanzar y verificar

```bash
ros2 launch rslidar_sdk start.py
```

En otra terminal:

```bash
# Tasa de scans
ros2 topic hz /rslidar_points
# Esperado: ~5 Hz

# Estadísticas (¿llegan datos sensatos?)
ros2 topic bw /rslidar_points
# Esperado: ~5-10 MB/s

# Visualización rápida en RViz2
ros2 run rviz2 rviz2
# Add → PointCloud2 → topic: /rslidar_points
# Fixed Frame: rslidar_frame
```

Tienes que ver una nube de puntos 3D estable centrada en el origen y
girando.

---

## 5. Integración con la URDF del rover

Tu URDF ya tiene definido el frame `rslidar_frame`. Lo carga
[`mobile_description/urdf/airy_lidar.xacro`](urdf/airy_lidar.xacro)
desde el resto de URDFs (incluido `swerve_gazebo.urdf.xacro` y
`robot_rover.urdf.xacro` con `use_airy:=true`).

Para activarlo en el robot real:

```bash
ros2 launch rover_description robot_state_publisher.launch.py use_airy:=true
```

El TF tree quedará:

```
base_footprint
   └── base_link
        └── rslidar_frame    ← origen del LiDAR (donde está montado)
```

Verifica el TF:

```bash
ros2 run tf2_tools view_frames
# Genera frames.pdf
```

---

## 6. Pipeline para navegación autónoma 3D con RTAB-Map + cámara

Tu plan: **RTAB-Map con cámara RGB-D + Airy LiDAR**. Ese stack es el más
completo (loop closure visual + estructura geométrica del LiDAR) pero es
también el más exigente en cómputo.

```
┌──────────────────┐                ┌──────────────────┐
│ /rslidar_points  │ 5 Hz, 30k pts  │  /camera/depth   │ 30 Hz, 640×480
│ (RoboSense Airy) │                │  /camera/color   │
└────────┬─────────┘                └─────────┬────────┘
         │                                    │
         │                                    │
         ▼                                    ▼
       ┌──────────────────────────────────────────┐
       │              RTAB-Map                    │
       │  ╭────────────╮  ╭──────────────────╮    │
       │  │ LiDAR ICP  │  │ Visual ORB feat. │    │
       │  │ alignment  │  │ + loop closure   │    │
       │  ╰────────────╯  ╰──────────────────╯    │
       │     ↳ Pose graph + global map (3D)       │
       └─────────────────┬────────────────────────┘
                         │  /map (OctoMap o grid 2D proj.)
                         │  /tf (map → odom → base_link)
                         ▼
                ┌──────────────────┐
                │       Nav2       │
                │  (planner, costmap, controller)
                └────────┬─────────┘
                         │  /cmd_vel
                         ▼
              swerve_drive_controller
                         │  joint commands
                         ▼
                feetech + hoverboard hardware
```

### Coste real medido en sistemas reales (CPU/RAM bajo carga sostenida)

| Componente | CPU (cores @ %) | RAM | Notas |
|------------|----------------|-----|-------|
| Driver `rslidar_sdk` (Airy) | 0.5 cores @ 80% | 200 MB | Procesa los UDP packets a point cloud |
| Driver cámara (RealSense D435i) | 1 core @ 70% | 400 MB | Imagen + depth + IMU |
| **RTAB-Map LiDAR + RGB-D** | **3-4 cores @ 70%** | **3-4 GB** | El más caro: ICP del LiDAR + extracción ORB de la cámara + base de datos |
| **Nav2** completo | 1-1.5 cores @ 40% | 600 MB | Global + local costmap, controller, planner |
| robot_state_publisher + ros2_control | 0.3 cores @ 30% | 300 MB | Bringup base |
| RViz (si lo dejas abierto) | 1 core @ 50% | 1 GB | Quítalo en producción |
| **TOTAL navegando** | **~6 cores activos al 60%** | **~5-6 GB** | Margen mínimo recomendado |

**Conclusión**: el stack que quieres correr necesita **mínimo 4 cores
físicos modernos a >2 GHz sostenidos** y **8 GB RAM** (idealmente 16 GB).

---

## 7. ¿Te llega la LattePanda con RTAB-Map + cámara + Airy?

**Conclusión corta: depende mucho del modelo, y para el stack completo
(RTAB-Map LiDAR + cámara + Nav2) sólo la Sigma va con holgura.**

| Modelo | CPU | Cores | RAM máx. | TDP | RTAB-Map + cám + Airy + Nav2 |
|--------|-----|-------|----------|-----|--------------------------------|
| **LattePanda V1** | Atom Z8350 | 4 @ 1.44 GHz | 4 GB | 4 W | ❌ No. Atom no aguanta ni el driver del Airy + RViz. |
| **LattePanda Alpha** | Core m3-8100Y | 2 @ 1.1 (T 3.4) | 8 GB | 5 W | ❌ No con RTAB-Map cámara+LiDAR. Sólo bringup + 2D LaserScan + Nav2 light. |
| **LattePanda Delta 432** | Celeron N4100 | 4 @ 1.1 (T 2.4) | 4 GB | 6 W | ❌ No. RTAB-Map saturará los 4 cores y la RAM se queda corta a 4 GB. |
| **LattePanda 3 Delta** | Celeron N5105 | 4 @ 2.0 (T 2.9) | 16 GB | 10 W | ⚠️ **Justo, no recomendado**. Verás drops de scans, planning a 1-2 Hz. Funcional para demos cortas, no para uso continuo. |
| **LattePanda Sigma (8 GB)** | i3-1340PE | 12 @ 1.8-4.7 | 16 GB | 28 W | ✅ Sí, con holgura. ~50% CPU sostenida con todo activo. |
| **LattePanda Sigma (16/32 GB)** | i3-1340PE | 12 | 16/32 GB | 28 W | ✅ Sobrado. Margen para añadir cámara extra, MoveIt, etc. |
| **Raspberry Pi 5 8 GB** | BCM2712 (Cortex-A76) | 4 @ 2.4 GHz | 8 GB | 8 W | ⚠️ Justa, similar a 3 Delta pero ~15% más CPU. Estrategia B viable. Necesita NVMe (no microSD) para que la BD de RTAB-Map no sea cuello de botella. |

### Lo que se te va a romper con RTAB-Map en una Latte modesta

Antes de meter la pasta en una Sigma, conoce los modos de fallo concretos
si fuerzas el stack completo en, p. ej., una 3 Delta:

1. **`rtabmap` empieza a soltar warnings tipo "memory management"** porque
   no consigue procesar nodos a la velocidad que entran. Pierdes loop closures.
2. **Drops de paquetes UDP del Airy**: la red llega, pero el driver no
   procesa todos. `ros2 topic hz /rslidar_points` reporta menos de 5 Hz.
3. **TF lag**: la latencia entre `/odom` y los scans crece, Nav2 ve obstáculos
   "del pasado" → planificación errática, oscilaciones.
4. **OOM (out of memory)** después de mapear 5-10 minutos: la base de datos
   de RTAB-Map crece y excede los 4 GB. El SO empieza a swapear → todo se
   ralentiza más → spiral.

Para evitar OOM hay que limitar `Mem/STMSize`, `Mem/MaxStMemSize` y la
densidad del feature extractor. Pero entonces pierdes calidad del SLAM.

### Mi recomendación según lo que tengas hoy

**Si es la 3 Delta o más modesta y te corre prisa**:

Hay un atajo viable: **degradar el stack a "RTAB-Map sólo cámara + Airy
proyectado a 2D"**. Es decir:

- RTAB-Map en modo **RGB-D only** (la cámara hace el SLAM visual).
- El Airy se filtra con [`pointcloud_to_laserscan`](https://github.com/ros-perception/pointcloud_to_laserscan)
  para sacar un `/scan` 2D que alimenta a Nav2 como obstáculo.
- Nav2 con costmaps 2D estándar.

Esto baja el coste de CPU a ~3 cores activos al 50%, lo que sí cabe en
una 3 Delta. Pierdes la información 3D para planificación pero
mantienes el loop closure visual.

**Si vas en serio con todo el stack 3D y la Latte es V1 / Alpha / Delta 432
/ 3 Delta**, **te recomiendo cambiar de placa**. Opciones por orden de
preferencia para tu caso:

1. **NVIDIA Jetson Orin Nano 8 GB Devkit** (~€500): la mejor opción
   robótica para 2026. 6 cores ARM A78 + GPU 1024 CUDA. ROS 2 Humble
   nativo desde NVIDIA. Acepta CUDA-acceleración para procesar point
   clouds y deep learning de visión. Consumo 7-15 W, ideal móvil.
2. **LattePanda Sigma 16 GB** (~€600): si prefieres x86 por compatibilidad
   con drivers Windows-side o software propietario. Misma capacidad que
   un NUC i5 moderno, sin GPU dedicada.
3. **Intel NUC 13 Pro / Beelink Mini PC i5-1240P** (~€400-500): más barato
   que la Sigma, mismo CPU class. Sin la integración compacta de la Latte
   pero más fácil de reparar/reemplazar.
4. **Raspberry Pi 5 8 GB** (~€90): tentador por el precio pero **NO te llega**.
   ARM Cortex-A76 @ 2.4 GHz × 4 es similar al Celeron N5105 — mismo
   problema de "te quedas corto con RTAB-Map + LiDAR + cámara".

### Compatibilidad de la cámara

Si vas con **RealSense D435/D435i** (lo más típico para RTAB-Map):

- En **x86 (Latte/NUC/Beelink)**: driver `librealsense2` + paquete
  `realsense2_camera` para ROS 2. Funciona en cualquiera de las opciones
  arriba sin drama.
- En **Jetson Orin Nano**: el SDK soporta Jetson oficialmente desde
  2023. Compilas `librealsense2` con `--with-cuda` para acelerar el
  alineado depth↔color.

Si vas con **ZED 2/2i** (Stereolabs):

- Sólo bien soportada en **NVIDIA con CUDA**. En Latte/x86 funciona pero
  consume mucho más CPU porque el algoritmo de stereo se queda en CPU.
  Es otro punto a favor de Jetson en tu setup.

---

## 7.b Configuración real: LattePanda 3 Delta con 8 GB RAM

Esta es la placa concreta que tiene este robot. Vamos al detalle.

### Recursos disponibles

| Recurso | Capacidad | Lo que el stack quiere | Margen |
|---------|-----------|------------------------|--------|
| CPU | 4 cores N5105 @ 2.0 GHz (turbo 2.9) | 4-5 cores @ 60% | **0% — saturada** |
| RAM | **8 GB** LPDDR4 | 5-6 GB stack + 1.5 GB SO + 1 GB caches | **~0.5 GB libres — al filo de OOM** |
| Almacenamiento | 64 GB eMMC | <10 GB necesarios | OK |
| Red | 1 Gbit + Wifi 6 | Suficiente | OK |
| TDP térmico | 10 W (sin tirar disipador a un caso pasivo) | Todo el stack levanta el TDP a 12-15 W | **Térmico — throttling probable** |

**El cuello de botella real son los 8 GB**. RTAB-Map mantiene en memoria
una base de datos de descriptores visuales, point clouds clave y nodos
del grafo de pose. Esa base de datos **crece con el tiempo**: cada loop
closure añade nodos, cada zona nueva del mapa añade descriptores. En 30
minutos de mapeo activo puedes pasar de 2 GB a 5 GB usados sólo por
RTAB-Map. Sumado al SO + cámara + LiDAR + Nav2, los 8 GB se acaban.

### Tres estrategias según ambición

#### Estrategia A — Stack completo, mapeos cortos (≤15 min)

Para demos o pruebas controladas en zonas ya conocidas. Funciona pero
necesitas mantener RTAB-Map a raya con tuning agresivo. Edita el yaml de
RTAB-Map con estos parámetros clave:

```yaml
Mem:
  STMSize: 30                  # Short-term memory: 30 nodos máx (default 10)
  IncrementalMemory: true      # Sólo mientras mapeas; ponlo a false después
  ReduceGraph: true            # Compacta nodos antiguos
  ImagePreDecimation: 2        # Imagen a la mitad antes de procesarla (320×240)
  ImagePostDecimation: 2

Vis:
  MaxFeatures: 500             # ORB features (default 1000) — la mitad
  CorType: 1                   # Cross-correlation, más barata que SIFT

Grid:
  RangeMax: 5.0                # Mapa local de sólo 5 m
  CellSize: 0.05               # Cells de 5 cm (default 0.05, OK)
  3D: false                    # IMPORTANTE: planificación 2D, no 3D

Optimizer:
  Iterations: 50               # default 100 — la mitad para ahorrar CPU
```

Adicionalmente:
- Cámara a **15 Hz**, no 30 Hz (ahorra 1 GB/s de bandwidth USB y CPU).
- Resolución de cámara **640×360** o **848×480** — RealSense D435
  acepta downscale on-board.
- LiDAR a 5 Hz (default Airy, no se puede bajar más).

Con esto, en una 3 Delta 8 GB te queda margen para mapeos de 10-15 minutos
sin OOM. Después del mapeo, **guarda el mapa con
`rtabmap_ros/MapAssembler`** y a partir de ahí RTAB-Map en modo
`Mem/IncrementalMemory: false` (sólo localiza, no añade nodos) usa
~1 GB en lugar de 5.

#### Estrategia B — Stack ligero pero funcional (RECOMENDADA para tu placa)

Renunciamos a RTAB-Map 3D LiDAR y usamos una arquitectura más ligera:

```
┌─────────────────────┐
│ /rslidar_points     │
│ (Airy, 5 Hz, 30k)   │
└──────────┬──────────┘
           │
           ▼
   pointcloud_to_laserscan
   (proyecta 3D → 2D /scan)
           │
           ▼
┌─────────────────────┐    ┌──────────────────────┐
│ /scan (2D, ~720 pts)│    │  /camera/depth + RGB │
└─────┬───────────────┘    │  (RealSense D435)    │
      │                    └──────────┬───────────┘
      │                               │
      ▼                               ▼
┌────────────────────┐   ┌──────────────────────┐
│   slam_toolbox     │   │      RTAB-Map         │
│ (mapping 2D, ~1 GB) │   │  RGB-D only (≈2 GB)   │
└──────────┬─────────┘   │  + visual loop closure │
           │             └──────────┬─────────────┘
           │                        │
           ▼                        ▼
    /map (occupancy 2D) ←── unifica → Nav2 (costmap 2D)
```

- **slam_toolbox** hace el mapping 2D a partir del Airy proyectado a 2D.
  Usa ~1 GB RAM, 1-2 cores.
- **RTAB-Map RGB-D only** (sin LiDAR) hace loop closure visual y
  mantiene una odometría visual de respaldo. Usa ~2 GB RAM, 2 cores.
- **Nav2** sobre el mapa 2D combinado.

**Coste real**: ~3-4 cores activos al 50%, **3-4 GB RAM**. **Cabe en tu
3 Delta 8 GB con holgura** (queda 4 GB libres para el SO y caches).

Pierdes:
- Información 3D para evitar obstáculos altos (ramas, mesas a media
  altura). El Airy 2D lo "convierte" en un LiDAR plano.
- Mapping volumétrico (Octomap).

Ganas:
- Estabilidad. No vas a tener OOMs.
- Latencia menor en Nav2 (costmap 2D es 10x más barato que 3D).
- Tiempo de loop closure visual más rápido porque RTAB-Map trabaja sólo
  con cámara.

Para **el 90% de la navegación de un rover de interior/exterior plano**,
esta estrategia es perfectamente suficiente.

#### Estrategia C — Solo LiDAR, sin cámara

Si quieres el SLAM más eficiente posible sobre tu 3 Delta:

- **FAST-LIO 2** con el Airy + IMU integrada (la del Airy si la usa, o
  una externa). Es **odometría LiDAR-inercial** pura, sin cámara.
- **slam_toolbox** sobre el `/scan` proyectado del Airy.
- **Nav2** sobre el mapa.

Coste: **~2 cores activos al 50%, 2 GB RAM**. Margen enorme.

Pierdes el visual loop closure (FAST-LIO no tiene loop closure interno).
Si el robot recorre el mismo espacio varias veces, la odometría
acumulará drift. Para mapas pequeños (<50 m) no es problema; para
exterior amplio sí.

### Mi recomendación concreta para tu 3 Delta 8 GB

Ve directo a **Estrategia B**: RTAB-Map RGB-D only + Airy proyectado a 2D
con slam_toolbox. Es el sweet spot que aprovecha tu cámara + LiDAR sin
saturar la placa.

Sólo pasa a Estrategia A si después de probar B necesitas sí o sí
información 3D para evitar obstáculos a media altura. Y si vas a la A,
ya estarás en el límite — un cambio de placa a Jetson o Sigma queda
cerca.

### Setup de software para Estrategia B

```bash
# Instalación de los paquetes
sudo apt install ros-${ROS_DISTRO}-slam-toolbox \
                 ros-${ROS_DISTRO}-rtabmap-ros \
                 ros-${ROS_DISTRO}-pointcloud-to-laserscan \
                 ros-${ROS_DISTRO}-realsense2-camera \
                 ros-${ROS_DISTRO}-nav2-bringup

# pointcloud_to_laserscan config (proyecta el Airy a un /scan 2D)
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
  --ros-args \
  -p target_frame:=base_link \
  -p min_height:=-0.1 \
  -p max_height:=1.5 \
  -p angle_min:=-3.14159 \
  -p angle_max:=3.14159 \
  -p range_min:=0.2 \
  -p range_max:=25.0 \
  -p scan_time:=0.2 \
  -r cloud_in:=/rslidar_points
```

Con eso ya tienes `/scan` para slam_toolbox y Nav2. Para la parte de
RTAB-Map RGB-D only, ejemplo de launch (resumido):

```python
Node(
  package='rtabmap_slam',
  executable='rtabmap',
  parameters=[{
    'subscribe_depth': True,
    'subscribe_rgb': True,
    'subscribe_scan_cloud': False,      # NO usar el LiDAR aquí
    'frame_id': 'base_link',
    'odom_frame_id': 'odom',
    'Mem/STMSize': '30',
    'Mem/ImagePreDecimation': '2',
    'Vis/MaxFeatures': '500',
    'Grid/3D': 'false',
    'Optimizer/Iterations': '50',
  }],
  remappings=[
    ('rgb/image', '/camera/color/image_raw'),
    ('rgb/camera_info', '/camera/color/camera_info'),
    ('depth/image', '/camera/aligned_depth_to_color/image_raw'),
  ],
)
```

### Métricas a vigilar mientras corres

```bash
# CPU/RAM en tiempo real
htop              # mira que ningún core esté al 100% sostenido
                  # mira que MEM no pase de 7.0 GB

# Drops del LiDAR
ros2 topic hz /rslidar_points
# Esperado constante a 5.0 Hz. Si baja a 4 o 3 → vas saturado.

# Latencia del TF (clave para Nav2)
ros2 topic delay /tf
# Esperado <50 ms. Si >100 ms → sintoma de saturación.

# Tamaño de la base de datos RTAB-Map (si usas Estrategia A)
ls -lh ~/.ros/rtabmap.db
# Vigila que no pase de 1-2 GB.
```

Si en pruebas reales ves CPU >90% sostenido o RAM acercándose a 7.5 GB,
**baja a Estrategia C** (sólo LiDAR, sin cámara) o **plantea cambio de
placa a Jetson Orin Nano / LattePanda Sigma**.

---

## 7.c Setup híbrido: LattePanda 3 Delta + Raspberry Pi 5

Si tienes ambas placas disponibles, esta es la **opción óptima**: cada una
hace una mitad del stack y se hablan por DDS sobre Ethernet directo.

### División de responsabilidades

```
LattePanda 3 Delta (control de bajo nivel)     |     Raspberry Pi 5 8 GB (percepción + nav)
────────────────────────────────────────────   |     ───────────────────────────────────────
ros2_control_node                              |     rslidar_sdk (driver del Airy)
feetech_hardware (servos, /dev/feetech_*)      |     realsense2_camera (driver D435i)
hoverboard_hardware (motores, /dev/hover_*)    |     RTAB-Map (RGB-D + LiDAR opcional)
swerve_drive_controller                        |     Nav2 (planner, costmap, controller)
robot_state_publisher                          |     slam_toolbox (si lo prefieres a RTAB)
teleop xpadneo                                 |     pointcloud_to_laserscan
─────────────                                  |     ─────────────
~2 cores @ 30%, ~1.5 GB                        |     ~3-4 cores @ 70%, ~5-6 GB
```

**Por qué esta división**:

- La LattePanda tiene **conectores USB y serie** físicos donde están los
  feetech y hoverboards. Los plugins de hardware deben correr donde están
  los puertos serie.
- La Pi 5 tiene **mejor USB 3.0** y **GbE** dedicado. Cámara y LiDAR
  Ethernet van mejor ahí.
- El **control en tiempo real** (50 Hz al feetech) queda aislado de la
  carga variable de RTAB-Map. **Cero jitter en los servos**, que es lo
  que más sufre cuando todo está junto.
- Si RTAB-Map se cuelga o la Pi se reinicia, los motores siguen recibiendo
  `cmd_vel` válido o, tras `cmd_vel_timeout`, paran de forma controlada.

### Configuración de red entre placas

Cable directo Ethernet entre la LattePanda y la Pi 5 (no necesita switch
ni router). Asígnales IPs estáticas en una subred dedicada:

LattePanda (`192.168.10.1`):

```yaml
# /etc/netplan/02-robot-link.yaml
network:
  version: 2
  ethernets:
    enp1s0:                          # adapta al nombre real
      addresses: [192.168.10.1/24]
      dhcp4: false
```

Raspberry Pi 5 (`192.168.10.2`):

```yaml
# /etc/netplan/02-robot-link.yaml
network:
  version: 2
  ethernets:
    eth0:
      addresses: [192.168.10.2/24]
      dhcp4: false
```

```bash
sudo netplan apply
ping -c 3 192.168.10.2   # desde la LattePanda
```

### Configuración DDS

ROS 2 usa DDS para descubrirse entre nodos. Por defecto multicast UDP — debe
funcionar entre las dos máquinas si están en la misma subred.

**En ambas placas**, mismo `ROS_DOMAIN_ID` (cualquier número 0-101):

```bash
# añade a ~/.bashrc en LAS DOS
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp   # opcional, recomendado, más estable
```

Verifica desde la Pi:

```bash
ros2 topic list
# Tienen que aparecer todos los topics de la LattePanda (joint_states, cmd_vel, ...).
```

### Sincronización del workspace

Mantener dos workspaces en sync es engorroso. Estrategia recomendada:

**Opción 1 — Filesystem compartido vía NFS** (la más limpia):
- LattePanda monta `/home/usuario/tarsbot/src` y la Pi lo accede vía NFS.
- Cada placa tiene su propio `build/` y `install/` (compilan independiente).
- `colcon build` se ejecuta en cada placa después de cada cambio en `src/`.

```bash
# En LattePanda (servidor NFS)
sudo apt install nfs-kernel-server
echo "/home/enric_talens/tarsbot/src 192.168.10.2(rw,sync,no_subtree_check)" | \
  sudo tee -a /etc/exports
sudo exportfs -ra

# En Pi 5 (cliente)
sudo apt install nfs-common
sudo mkdir -p /home/pi/tarsbot/src
echo "192.168.10.1:/home/enric_talens/tarsbot/src /home/pi/tarsbot/src nfs defaults 0 0" | \
  sudo tee -a /etc/fstab
sudo mount -a
```

**Opción 2 — Repo Git con ramas idénticas**:
- Más simple si ya usas git.
- Cada placa hace su `git pull` antes de cada sesión.
- `colcon build` separado.

### Bringup en cada placa

LattePanda (control):

```bash
ros2 launch rover_control simple_mover.launch.py
```

Pi 5 (percepción + nav):

```bash
# Terminal 1: drivers de sensores
ros2 launch rslidar_sdk start.py
ros2 launch realsense2_camera rs_launch.py \
   pointcloud.enable:=true depth.profile:=640x480x15 color.profile:=640x480x15

# Terminal 2: SLAM (Estrategia B)
ros2 launch rtabmap_launch rtabmap.launch.py \
   rgb_topic:=/camera/color/image_raw \
   depth_topic:=/camera/aligned_depth_to_color/image_raw \
   camera_info_topic:=/camera/color/camera_info \
   subscribe_scan_cloud:=false \
   frame_id:=base_link

# Terminal 3: Nav2
ros2 launch nav2_bringup navigation_launch.py params_file:=src/navigation/params/nav2_params.yaml
```

### Pegas a tener en cuenta del setup dual-PC

1. **Sincronización de tiempo**: si los relojes de las dos placas se
   desfasan más de unos pocos ms, el TF tree empieza a dar warnings
   "extrapolation into the past". Solución: instalar `chrony` o `ntp`
   en ambas y que la Pi tome la hora de la LattePanda (o de un servidor
   NTP común si tienes red).

   ```bash
   # En ambas placas
   sudo apt install chrony
   # Editar /etc/chrony/chrony.conf
   # En la Pi: añadir "server 192.168.10.1 iburst minpoll 0 maxpoll 4"
   ```

2. **Bandwidth de la red**: el point cloud del Airy a 5 Hz es ~10 MB/s
   crudo. Si lo retransmites por la red entre placas, satura una décima
   parte del GbE. Va sobrado, pero **no envíes RViz remoto en paralelo**
   o se acumula latencia.

3. **Buffer overflow en topics grandes**: configura QoS de DDS con buffer
   más grande para `/rslidar_points` y `/camera/depth/image`:

   ```yaml
   # cyclonedds.xml en /etc/cyclonedds/
   <CycloneDDS>
     <Domain id="any">
       <General>
         <NetworkInterface>eth0</NetworkInterface>
       </General>
       <Internal>
         <ReceiveBufferSize>10MB</ReceiveBufferSize>
       </Internal>
     </Domain>
   </CycloneDDS>
   ```

   ```bash
   export CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml
   ```

### Cuando vale la pena el setup dual-PC y cuándo no

**SÍ vale la pena si**:
- Tienes ya las dos placas (no inviertes nada extra).
- Vas a iterar mucho con SLAM/Nav2 y quieres reiniciar percepción sin
  tirar el bringup de motores.
- El robot va a estar varios años en uso y la fiabilidad es prioridad.

**NO vale la pena si**:
- Estás haciendo un demo de una semana y prefieres simplicidad.
- No tienes un cable Ethernet limpio entre las dos placas.
- Vas a sustituir todo por una Sigma o Jetson en breve y este es transitorio.

### Resumen para tu caso (Pi 5 8GB + LattePanda 3 Delta 8GB)

Recomendación: **dual-PC con la Pi 5 al frente y la LattePanda de control**.
Es el setup que más rendimiento te saca por euro invertido (cero, ya
tienes ambas) y resuelve por construcción los problemas de saturación
que tendrías con cualquier de las dos en solo.

---

## 8. Setup paso a paso — Opción 1 + Wi-Fi remoto (PLAN ELEGIDO)

Esta sección consolida todos los pasos para arrancar mañana sin tener
que rebuscar por el documento. Cada paso es ejecutable en orden.

### 8.1 Hardware previo

Antes de tocar nada en software:

- [ ] Cable Ethernet directo entre LattePanda y Pi 5 (CAT5e mínimo, CAT6
      mejor). O un switch GbE unmanaged si vas a meter el Airy en la
      misma red interna.
- [ ] M.2 conectado físicamente al slot de la LattePanda (apaga, mete el
      M.2 en el slot M-key 2280 de la placa, atornilla).
- [ ] Sensores conectados:
  - RealSense D435i → USB 3.0 de la **Pi 5**.
  - RoboSense Airy → switch (Opción A de la sección 7.c) o adaptador
    USB-Ethernet de la Pi (Opción B).
  - Dongles serie feetech (×2) y hoverboard (×2) → USB de la **LattePanda**.
- [ ] Las dos placas conectadas al Wi-Fi de casa (donde estará el Dev PC).

### 8.2 Verificación del M.2

Con el M.2 ya en la LattePanda, **antes de formatearlo**:

```bash
sudo apt install smartmontools
sudo lsblk -d -o NAME,ROTA,SIZE,MODEL,TRAN
# Anota el dispositivo: /dev/nvme0n1 o /dev/sda

# NVMe:
sudo smartctl -a /dev/nvme0n1
# SATA:
sudo smartctl -a /dev/sda
```

Buscar:
- `Critical Warning` debe ser `0x00`.
- `Percentage Used` (NVMe) o `Wear_Leveling_Count` (SATA) idealmente <50%.
- `Reallocated_Sector_Ct` (SATA) o `Media and Data Integrity Errors` (NVMe) deben ser 0.

Test corto de salud:
```bash
sudo smartctl -t short /dev/nvme0n1   # tarda 1-2 minutos
sleep 120
sudo smartctl -l selftest /dev/nvme0n1
# Esperado: "Without error" en el primer entry
```

Si la salud es **buena**:
```bash
sudo wipefs -a /dev/nvme0n1
sudo parted /dev/nvme0n1 mklabel gpt
sudo parted /dev/nvme0n1 mkpart primary ext4 0% 100%
sudo mkfs.ext4 -O ^has_journal -L robot_storage /dev/nvme0n1p1
sudo mkdir -p /mnt/m2
echo "LABEL=robot_storage /mnt/m2 ext4 defaults,noatime,nodiratime 0 2" | \
  sudo tee -a /etc/fstab
sudo mount -a
```

Velocidad real:
```bash
sudo dd if=/dev/zero of=/mnt/m2/test.bin bs=1M count=2048 conv=fsync
# Esperado: >150 MB/s. Si <50 MB/s descártalo.
sudo rm /mnt/m2/test.bin
```

Si la salud es **mala**: salta a "Plan B" abajo.

#### Plan B (M.2 inservible)

Si el M.2 está al final de su vida, vas a **Estrategia C** del MD: cambia
RTAB-Map por **slam_toolbox + FAST-LIO 2** que no usa BD en disco. La
microSD de la Pi aguanta. Pierdes el visual loop closure pero el robot
navega sin problemas.

Resumen del cambio:
- En lugar de `rtabmap_slam`, lanza `slam_toolbox` y `fast_lio`.
- No hace falta NFS (todo en RAM en la Pi).
- El resto del setup (control en LattePanda, dual-PC, Wi-Fi remoto) es
  idéntico.

### 8.3 Topología de red completa

```
             ┌────────────┐
             │  Dev PC    │
             │  RViz      │
             │ 192.168.1.50│
             └─────┬──────┘
                   │ Wi-Fi
              ┌────┴────┐
              │ Router  │
              │ casa    │
              └────┬────┘
                   │ Wi-Fi
       ┌───────────┴──────────────┐
       │                          │
  192.168.1.100             192.168.1.101
       │                          │
┌──────┴───────┐           ┌──────┴───────┐
│ LattePanda   │           │   Pi 5       │
│ Eth: 10.10.1 │ ◄── GbE ──┤ Eth: 10.10.2 │
└──┬───────────┘ directo   └──────────────┘
   │ USB-serial            │ USB 3.0     │ Switch / Eth
   ▼                       ▼              ▼
servos+motores        RealSense       RoboSense Airy
                                       192.168.10.200
```

Cada placa tiene **dos IPs simultáneas**:
- LattePanda: `192.168.10.1` (interna robot) + `192.168.1.100` (Wi-Fi)
- Pi 5: `192.168.10.2` (interna robot) + `192.168.1.101` (Wi-Fi)
- Dev PC: solo `192.168.1.50` (Wi-Fi)

### 8.4 Configuración de IPs (netplan)

**LattePanda** — `/etc/netplan/02-robot.yaml`:

```yaml
network:
  version: 2
  ethernets:
    enp1s0:                   # ajustar al nombre real (ip link show)
      addresses: [192.168.10.1/24]
      dhcp4: false
  wifis:
    wlp2s0:                   # ajustar nombre real
      access-points:
        "TU_SSID":
          password: "TU_PASSWORD"
      addresses: [192.168.1.100/24]
      gateway4: 192.168.1.1
      nameservers:
        addresses: [8.8.8.8, 1.1.1.1]
      dhcp4: false
```

**Pi 5** — `/etc/netplan/02-robot.yaml`:

```yaml
network:
  version: 2
  ethernets:
    eth0:
      addresses: [192.168.10.2/24]
      dhcp4: false
  wifis:
    wlan0:
      access-points:
        "TU_SSID":
          password: "TU_PASSWORD"
      addresses: [192.168.1.101/24]
      gateway4: 192.168.1.1
      nameservers:
        addresses: [8.8.8.8, 1.1.1.1]
      dhcp4: false
```

```bash
sudo netplan apply
```

Test de conectividad triangular:
```bash
# Desde LattePanda
ping -c 3 192.168.10.2     # Pi por Ethernet
ping -c 3 192.168.1.101    # Pi por Wi-Fi
ping -c 3 192.168.1.50     # Dev PC

# Desde Pi 5
ping -c 3 192.168.10.1     # LattePanda Ethernet
ping -c 3 192.168.1.100    # LattePanda Wi-Fi
ping -c 3 192.168.1.50     # Dev PC

# Desde Dev PC
ping -c 3 192.168.1.100
ping -c 3 192.168.1.101
```

Si Wi-Fi entre las placas y Dev PC no llega: el router probablemente tiene
**AP isolation** activado. Desactívalo en su config web.

### 8.5 NFS — M.2 de LattePanda → Pi 5

**LattePanda** (servidor):

```bash
sudo apt install nfs-kernel-server
sudo mkdir -p /mnt/m2/rtabmap /mnt/m2/ws_src
sudo chown $USER:$USER /mnt/m2/rtabmap /mnt/m2/ws_src

# Si ya tienes el workspace en la LattePanda, muévelo al M.2 para
# compartirlo con la Pi:
mv ~/tarsbot/src/* /mnt/m2/ws_src/
ln -sf /mnt/m2/ws_src ~/tarsbot/src

sudo tee -a /etc/exports <<'EOF'
/mnt/m2/rtabmap  192.168.10.2(rw,sync,no_subtree_check,async,no_root_squash)
/mnt/m2/ws_src   192.168.10.2(rw,sync,no_subtree_check,async,no_root_squash)
EOF

sudo exportfs -ra
sudo systemctl restart nfs-kernel-server
```

**Pi 5** (cliente):

```bash
sudo apt install nfs-common
sudo mkdir -p /mnt/rtabmap /home/$USER/tarsbot/src

sudo tee -a /etc/fstab <<'EOF'
192.168.10.1:/mnt/m2/rtabmap  /mnt/rtabmap  nfs rsize=65536,wsize=65536,timeo=14,intr,_netdev 0 0
192.168.10.1:/mnt/m2/ws_src   /home/PI_USER/tarsbot/src  nfs rsize=65536,wsize=65536,timeo=14,intr,_netdev 0 0
EOF

# (sustituye PI_USER por el usuario real de la Pi)
sudo mount -a

ls /mnt/rtabmap                         # debe estar vacío de momento
ls /home/$USER/tarsbot/src              # debe listar lo del workspace
```

### 8.6 Sincronización de tiempo (chrony)

**LattePanda** (server local):

```bash
sudo apt install chrony

sudo tee -a /etc/chrony/chrony.conf <<'EOF'

# Permite que la Pi nos pida la hora
allow 192.168.10.0/24

# Servidor local incluso sin internet
local stratum 8
EOF

sudo systemctl restart chrony
```

**Pi 5** (cliente):

```bash
sudo apt install chrony

# Edita /etc/chrony/chrony.conf y añade al inicio (antes de los pool):
sudo sed -i '1i server 192.168.10.1 iburst minpoll 0 maxpoll 4' \
  /etc/chrony/chrony.conf

sudo systemctl restart chrony
chronyc sources -v                    # debe ver 192.168.10.1 con "*"
```

**Dev PC**: si está en la misma red Wi-Fi y el router le sirve NTP, no
hace falta tocar nada. Si quieres que también se sincronice con la
LattePanda:
```bash
sudo sed -i '1i server 192.168.1.100 iburst' /etc/chrony/chrony.conf
sudo systemctl restart chrony
```

### 8.7 CycloneDDS multi-interfaz (clave para Wi-Fi remoto)

**LattePanda** — `~/cyclonedds.xml`:

```xml
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="enp1s0"/>
        <NetworkInterface name="wlp2s0"/>
      </Interfaces>
      <AllowMulticast>spdp</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <Peers>
        <Peer Address="192.168.10.2"/>
        <Peer Address="192.168.1.50"/>
        <Peer Address="192.168.1.101"/>
      </Peers>
    </Discovery>
    <Internal>
      <ReceiveBufferSize>10MB</ReceiveBufferSize>
    </Internal>
  </Domain>
</CycloneDDS>
```

**Pi 5** — `~/cyclonedds.xml`:

```xml
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="eth0"/>
        <NetworkInterface name="wlan0"/>
      </Interfaces>
      <AllowMulticast>spdp</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <Peers>
        <Peer Address="192.168.10.1"/>
        <Peer Address="192.168.1.50"/>
        <Peer Address="192.168.1.100"/>
      </Peers>
    </Discovery>
    <Internal>
      <ReceiveBufferSize>10MB</ReceiveBufferSize>
    </Internal>
  </Domain>
</CycloneDDS>
```

**Dev PC** — `~/cyclonedds.xml`:

```xml
<?xml version="1.0" encoding="UTF-8"?>
<CycloneDDS xmlns="https://cdds.io/config">
  <Domain id="any">
    <General>
      <Interfaces>
        <NetworkInterface name="wlp3s0"/>
      </Interfaces>
      <AllowMulticast>spdp</AllowMulticast>
    </General>
    <Discovery>
      <ParticipantIndex>auto</ParticipantIndex>
      <Peers>
        <Peer Address="192.168.1.100"/>
        <Peer Address="192.168.1.101"/>
      </Peers>
    </Discovery>
  </Domain>
</CycloneDDS>
```

**En las 3 máquinas**, añade a `~/.bashrc`:
```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$HOME/cyclonedds.xml
```

`source ~/.bashrc` o reabre terminal.

**Firewall**: si UFW está activo, abre el rango DDS:
```bash
sudo ufw allow proto udp from any to any port 7400:7500
sudo ufw reload
```

**Test triangular**:
```bash
# LattePanda
ros2 topic pub /test std_msgs/String "data: hola"

# Pi 5 (en otra ventana)
ros2 topic echo /test     # debe recibir

# Dev PC (en otra ventana)
ros2 topic echo /test     # debe recibir también
```

Si los tres funcionan, **DDS multi-interfaz OK**.

### 8.8 Workspace en la Pi 5

Con el `src/` ya montado vía NFS desde la LattePanda, sólo compilas lo
que necesita la Pi:

```bash
cd ~/tarsbot
sudo apt install ros-${ROS_DISTRO}-rtabmap-ros \
                 ros-${ROS_DISTRO}-realsense2-camera \
                 ros-${ROS_DISTRO}-slam-toolbox \
                 ros-${ROS_DISTRO}-nav2-bringup \
                 ros-${ROS_DISTRO}-pointcloud-to-laserscan \
                 libpcap-dev libyaml-cpp-dev libprotobuf-dev protobuf-compiler

# Compila SOLO los paquetes que la Pi necesita:
colcon build --packages-select rslidar_sdk \
             --cmake-args -DROS_VERSION=2

# Si tienes paquetes de percepción/navegación propios:
colcon build --packages-select rover_perception navigation rover_description
source install/setup.bash
```

### 8.9 Bringup en orden

Ventana 1 — **LattePanda (control)**:

```bash
cd ~/tarsbot && source install/setup.bash
ros2 launch rover_control simple_mover.launch.py
```

Ventana 2 — **Pi 5 (drivers de sensores)**:

```bash
cd ~/tarsbot && source install/setup.bash

# Driver Airy
ros2 launch rslidar_sdk start.py &

# Cámara RealSense (15 Hz para no saturar)
ros2 launch realsense2_camera rs_launch.py \
    depth_module.profile:=848x480x15 \
    rgb_camera.profile:=848x480x15 \
    pointcloud.enable:=false \
    align_depth.enable:=true &

# pointcloud → laserscan 2D para Nav2
ros2 run pointcloud_to_laserscan pointcloud_to_laserscan_node \
    --ros-args \
    -p target_frame:=base_link \
    -p min_height:=-0.1 -p max_height:=1.5 \
    -p angle_min:=-3.14159 -p angle_max:=3.14159 \
    -p range_min:=0.2 -p range_max:=25.0 \
    -p scan_time:=0.2 \
    -r cloud_in:=/rslidar_points &

# Comprime imagen para Wi-Fi
ros2 run image_transport republish raw compressed \
    --ros-args --remap in:=/camera/color/image_raw \
                       --remap out/compressed:=/camera/color/image_raw/compressed &
```

Ventana 3 — **Pi 5 (RTAB-Map)**:

```bash
ros2 launch rtabmap_launch rtabmap.launch.py \
    rgb_topic:=/camera/color/image_raw \
    depth_topic:=/camera/aligned_depth_to_color/image_raw \
    camera_info_topic:=/camera/color/camera_info \
    scan_cloud_topic:=/rslidar_points \
    subscribe_scan_cloud:=true \
    subscribe_rgbd:=true \
    frame_id:=base_link \
    odom_frame_id:=odom \
    database_path:=/mnt/rtabmap/rtabmap.db \
    args:="-d --Mem/STMSize 30 --Mem/ImagePreDecimation 2 --Vis/MaxFeatures 500 --Optimizer/Iterations 50 --Grid/3D false"
```

Ventana 4 — **Pi 5 (Nav2)**:

```bash
ros2 launch nav2_bringup navigation_launch.py \
    use_sim_time:=false \
    params_file:=/home/$USER/tarsbot/src/navigation/params/nav2_params.yaml
```

Ventana 5 — **Dev PC (RViz por Wi-Fi)**:

```bash
rviz2
# Configura QoS Best Effort en los displays de PointCloud2 e Image.
# Suscríbete a /camera/color/image_raw/compressed (no al raw).
```

### 8.10 Verificación final

En `htop` de cada máquina:

| Máquina | CPU media esperada | RAM esperada |
|---------|--------------------|----------------|
| LattePanda | 20-30% (4 cores) | ~1.5 GB |
| Pi 5 | 60-70% (4 cores) | ~5-6 GB |
| Dev PC | <10% | <500 MB (solo RViz) |

Topics que tienen que existir y publicar:

```bash
# Desde Dev PC
ros2 topic hz /joint_states              # ~50 Hz (LattePanda)
ros2 topic hz /rslidar_points            # 5 Hz (Pi)
ros2 topic hz /camera/color/image_raw    # 15 Hz (Pi)
ros2 topic hz /odom                      # ≥ 5 Hz (RTAB-Map en Pi)
ros2 topic hz /map                       # 1 Hz (Nav2 en Pi)
ros2 topic hz /tf                        # alta frecuencia
```

Si los Hz son los esperados y RViz muestra el robot + nube de puntos +
cámara fluidos, **el setup está completo**.

### 8.11 Troubleshooting rápido

| Síntoma | Causa probable | Fix |
|---------|----------------|-----|
| `ros2 topic list` desde Dev PC vacío | DDS no atraviesa Wi-Fi | Revisa `cyclonedds.xml` peers, AP isolation, ROS_DOMAIN_ID |
| TF "extrapolation into the past" | Relojes desincronizados | `chronyc sources -v` debe mostrar fuente activa, drift <10 ms |
| RTAB-Map crash con OOM | Pi 5 al límite de RAM | Reduce `Mem/STMSize` a 20, `Vis/MaxFeatures` a 300 |
| `/rslidar_points` con drops en Pi | Bandwidth NFS o switch | Conecta el Airy al switch; no encadenes USB-Eth |
| RViz se queda colgado | Wi-Fi saturado | Cambia displays a Best Effort QoS, usa imagen `compressed`, throttle del point cloud |
| Servos con jitter al pulsar stick | Otra cosa además del control en la LattePanda | Revisa que NO has dejado RViz corriendo en la LattePanda |
| NFS lento o se cuelga | Cable Ethernet a 100 Mbps en vez de Gbps | `ethtool enp1s0` debe decir "1000baseT/Full" |

---

## Notas para reanudar mañana

Empieza por el paso 8.2 (verificar SMART del M.2). Si el M.2 está sano,
sigue secuencialmente hasta el 8.10. Si está dañado, salta al "Plan B"
del paso 8.2 y usa la microSD de la Pi con slam_toolbox + FAST-LIO 2 en
lugar de RTAB-Map. El resto del setup (red, dual-PC, Wi-Fi remoto) es
idéntico.

Tiempo estimado total de setup limpio (sin imprevistos): **2-3 horas**.

---

## 8. Comprobaciones rápidas antes del primer uso

```bash
# 1. Driver y stream
ros2 launch rslidar_sdk start.py
ros2 topic hz /rslidar_points         # ~5 Hz constante
ros2 topic bw /rslidar_points         # ~5-10 MB/s

# 2. Frame TF correcto
ros2 run tf2_ros tf2_echo base_link rslidar_frame
# Esperado: traslación que coincide con la posición física del LiDAR

# 3. Visualización
ros2 run rviz2 rviz2
# RobotModel + PointCloud2 (topic /rslidar_points, frame rslidar_frame)

# 4. Carga de CPU mientras corre el LiDAR
htop
# Si UN core está al 95% sostenido sólo con el driver, es que tu PC va corto
# para procesarlo. Si todos están a 30% o menos, vas bien para añadir SLAM.
```

---

## 9. Consejos finales

- **Pon el Airy lo más alto posible y nivelado**. El FOV vertical es 0–90°
  (mira hacia arriba), así que cuanto más alto esté el sensor, más rango
  útil al frente del robot. Si lo pones bajo y agachado, "ve" sólo paredes.
- **Evita pintura blanca brillante o cristales** en su rango directo durante
  los primeros tests. Devuelven retornos saturados que confunden algoritmos
  de SLAM.
- **Calibración del frame**: la primera vez compara los puntos contra
  RViz y ajusta el `xyz` y `rpy` del joint `rslidar_joint` en
  `airy_lidar.xacro` hasta que veas las paredes alineadas con la realidad.
- **Mapas estáticos para Nav2**: arranca grabando con FAST-LIO un par de
  pasadas por la zona y guarda el mapa. Después usa el mapa estático para
  navegar y FAST-LIO sólo para `/odom`.

---

## 10. Para saber qué placa tienes

Si no estás seguro del modelo de tu LattePanda:

```bash
# CPU
cat /proc/cpuinfo | grep "model name" | head -1

# Memoria
free -h

# Tipo de máquina
sudo dmidecode | grep -i "product name\|version"
```

Pega la salida del primer comando y te confirmo en qué fila de la tabla
encajas y qué stack te puede correr cómodo.
