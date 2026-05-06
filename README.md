# 🤖 LiDAR-Camera Fusion Pipeline — ROS2 Jazzy + Gazebo Harmonic

> Détection d'obstacles 3D et cartographie SLAM par fusion de capteurs LiDAR et caméra sur un robot différentiel simulé.

![ROS2](https://img.shields.io/badge/ROS2-Jazzy-blue?logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-orange)
![Ubuntu](https://img.shields.io/badge/Ubuntu-24.04-purple?logo=ubuntu)
![License](https://img.shields.io/badge/License-MIT-green)

---

## 📋 Description

Ce projet implémente un pipeline complet de **fusion LiDAR-Caméra** sous ROS2 Jazzy et Gazebo Harmonic. Un robot différentiel explore autonomiquement une salle en effectuant une **trajectoire de couverture zigzag**, scanne les obstacles colorés avec son LiDAR 2D, colore le nuage de points avec l'image de la caméra RGB, et construit une **carte 2D en temps réel** via SLAM Toolbox.

### Fonctionnalités principales

- 🔴 **Fusion LiDAR-Caméra** : projection pinhole 3D→2D, coloration du nuage de points
- 🟠 **Détection d'obstacles** : clustering DBSCAN (PCL), bounding boxes dans RViz2
- 🟢 **SLAM** : cartographie 2D temps réel avec SLAM Toolbox
- 🔵 **Coverage path** : trajectoire zigzag autonome avec évitement d'obstacles
- 🟣 **Simulation** : salle 8×8m avec 15 obstacles colorés dans Gazebo Harmonic

---

## 🏗️ Architecture

```
fusion_ws2/src/
├── robot_description/          # URDF, plugins Gazebo, monde SDF
│   ├── urdf/robot.urdf.xacro   # Robot différentiel (LiDAR + caméra)
│   ├── worlds/colored_room.sdf # Salle 8×8m avec 15 obstacles colorés
│   ├── config/
│   │   ├── gz_bridge.yaml      # Mapping topics Gazebo ↔ ROS2
│   │   └── slam_toolbox.yaml   # Config SLAM Toolbox
│   └── launch/
│       ├── gazebo.launch.py    # Gazebo seul
│       └── coverage_slam.launch.py  # Pipeline complet
│
├── sensor_preprocessing/       # Prétraitement capteurs
│   └── src/
│       ├── scan_to_pointcloud.cpp   # LaserScan → PointCloud2
│       └── image_preprocessor.cpp  # Rectification image
│
├── lidar_camera_fusion/        # Node de fusion central
│   └── src/fusion_node.cpp     # Projection + clustering + obstacles
│
└── coverage_navigator/         # Trajectoire autonome
    └── coverage_navigator/
        └── coverage_node.py    # Zigzag coverage path
```

### Arbre TF2

```
map
└── odom
    └── base_footprint
        └── base_link
            ├── lidar_link              (LiDAR 2D, 360°, 10m)
            ├── camera_link
            │   └── camera_optical_link (REP-103)
            ├── left_wheel
            ├── right_wheel
            └── caster_link
```

### Topics ROS2

| Topic | Type | Direction |
|-------|------|-----------|
| `/scan` | `LaserScan` | Gazebo → ROS2 |
| `/camera/image_raw` | `Image` | Gazebo → ROS2 |
| `/scan_cloud` | `PointCloud2` | sensor_preprocessing |
| `/fused_cloud` | `PointCloud2 XYZRGB` | fusion_node |
| `/detection_image` | `Image` | fusion_node |
| `/obstacles` | `MarkerArray` | fusion_node |
| `/map` | `OccupancyGrid` | slam_toolbox |
| `/cmd_vel` | `Twist` | coverage_node → Gazebo |

---

## 🔧 Prérequis

- Ubuntu 24.04
- ROS2 Jazzy
- Gazebo Harmonic
- Python 3.12+

---

## 📦 Installation

### 1. Cloner le dépôt

```bash
mkdir -p ~/fusion_ws2/src
cd ~/fusion_ws2/src
git clone https://github.com/yasssouuw/lidar-camera-fusion-ros2.git .
```

### 2. Installer les dépendances

```bash
sudo apt install -y \
  ros-jazzy-slam-toolbox \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-laser-geometry \
  ros-jazzy-tf2-sensor-msgs \
  ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-cv-bridge \
  ros-jazzy-image-transport \
  ros-jazzy-message-filters \
  ros-jazzy-visualization-msgs \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-teleop-twist-keyboard \
  libopencv-dev libpcl-dev
```

### 3. Build

```bash
cd ~/fusion_ws2
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

---

## 🚀 Lancement

### Pipeline complet (Gazebo + SLAM + Coverage + RViz2)

```bash
source ~/fusion_ws2/install/setup.bash
ros2 launch robot_description coverage_slam.launch.py
```

Le robot démarre automatiquement la trajectoire zigzag après 14 secondes.

### Gazebo seul

```bash
ros2 launch robot_description gazebo.launch.py
```

### Téléopération manuelle

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

| Touche | Action |
|--------|--------|
| `i` | Avancer |
| `,` | Reculer |
| `j` | Tourner gauche |
| `l` | Tourner droite |
| `k` | Stop |

---

## 🎮 Configuration RViz2

Après lancement, ouvrir RViz2 et configurer :

| Display | Topic | Paramètre |
|---------|-------|-----------|
| `Map` | `/map` | Durability: Transient Local |
| `LaserScan` | `/scan` | Reliability: Best Effort, Size: 0.04m |
| `PointCloud2` | `/fused_cloud` | Color Transformer: **RGB8** |
| `MarkerArray` | `/obstacles` | Reliability: Reliable |
| `Image` | `/detection_image` | Reliability: Best Effort |
| `RobotModel` | `/robot_description` | — |

**Fixed Frame** : `odom` (puis `map` une fois SLAM initialisé)

---

## ⚙️ Paramètres

### Fusion node (`config/fusion.yaml`)

```yaml
fusion_node:
  ros__parameters:
    fx: 554.25          # Distance focale X (px)
    fy: 554.25          # Distance focale Y (px)
    cx: 320.0           # Point principal X
    cy: 240.0           # Point principal Y
    cluster_tolerance: 0.3   # Distance max clustering (m)
    min_cluster_size: 5
    max_cluster_size: 500
```

### Coverage navigator (`config/coverage.yaml`)

```yaml
coverage_node:
  ros__parameters:
    room_size: 7.0        # Zone explorable (m)
    lane_spacing: 0.5     # Espacement passes zigzag (m)
    linear_speed: 0.3     # Vitesse avance (m/s)
    angular_speed: 0.6    # Vitesse rotation (rad/s)
    obstacle_dist: 0.45   # Distance déclenchement évitement (m)
```

---

## 🧠 Principe de la fusion LiDAR-Caméra

La projection pinhole transforme chaque point 3D `P = (X, Y, Z)` en pixel `(u, v)` :

```
u = fx · X/Z + cx
v = fy · Y/Z + cy
```

Le point est coloré avec le pixel BGR de l'image correspondant à `(u, v)`. Les points colorés sont ensuite clusterisés par **EuclideanClusterExtraction** (PCL) pour détecter les obstacles.

---

## 📁 Structure des packages

### robot_description
- **URDF** : châssis 30×20×8cm, roues 4cm, LiDAR centré, caméra frontale
- **Plugins Gazebo** : `DiffDrive`, `JointStatePublisher`, `gpu_lidar`, `camera`
- **Monde** : salle 8×8m, 4 murs, 15 obstacles (boîtes + cylindres colorés)

### sensor_preprocessing
- `scan_to_pointcloud` : `LaserScan` → `PointCloud2` via `laser_geometry` + TF2
- `image_preprocessor` : resize + undistort optionnel (caméra réelle)

### lidar_camera_fusion
- Synchronisation `ApproximateTime` (cloud + image)
- Transform TF2 → `camera_optical_link`
- Projection pinhole + coloration BGR
- VoxelGrid (5cm) + EuclideanCluster
- Publication `MarkerArray` (CUBE + TEXT distance)

### coverage_navigator
- Génération waypoints boustrophedon
- Machine à états : `ROTATING → MOVING → AVOIDING`
- Évitement obstacles via secteurs LaserScan (avant/gauche/droite)

---

## 📊 Résultats

- **15 obstacles** détectés et encadrés dans RViz2
- **Carte SLAM** construite en ~3 minutes de couverture
- **Nuage coloré** en temps réel à ~10 Hz
- **Coverage** : ~98% de la surface avec pas de 0.5m

---

## 🔮 Perspectives

- Intégration caméra USB réelle + calibration intrinsèque
- Navigation autonome avec Nav2
- LiDAR 3D pour fusion volumétrique
- Détection par deep learning (YOLO) sur l'image de détection

---

## 👤 Auteur

**Yas** — 3ème année RSI, USTHB Alger  
Projet de Robotique et Systèmes Intelligents — 2025/2026

---