# Robot mobile en simulation sous ROS 2

Un robot à deux roues équipé d'un lidar 360° navigue dans Gazebo jusqu'à un point cible en évitant les obstacles. Il est piloté par des nœuds ROS 2 écrits en Python et visualisé dans RViz.

![Simulateur 2D : le robot contourne les obstacles jusqu'à la cible](media/sim2d.gif)

> Ce GIF vient du simulateur 2D du dépôt ([tools/sim2d.py](tools/sim2d.py)), qui pilote le robot avec **la même logique** que le nœud ROS 2 `goal_follower`. La vidéo Gazebo + RViz se génère avec [scripts/record_demo.sh](scripts/record_demo.sh) (voir [Vidéo](#enregistrer-la-vidéo-f6)).

| | |
|---|---|
| **OS** | Ubuntu 24.04 |
| **ROS 2** | Jazzy |
| **Simulateur** | Gazebo Harmonic (`gz sim`) via `ros_gz` |
| **Langage** | Python 3 (`rclpy`) |
| **Visualisation** | RViz 2 |

---

## Démarrage rapide

```bash
# 1. Installer ROS 2 Jazzy + Gazebo (une seule fois)
./scripts/install_ros2_jazzy.sh

# 2. Compiler le paquet
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

# 3. Lancer toute la démonstration en une seule commande
ros2 launch robot_sim demo.launch.py
```

Gazebo s'ouvre avec l'arène, RViz affiche le lidar, la trajectoire et la cible, et le robot part vers le point **(5.0, 0.0)**.

### Variantes

```bash
ros2 launch robot_sim demo.launch.py goal_x:=4.5 goal_y:=1.8   # autre cible
ros2 launch robot_sim demo.launch.py mode:=avoid               # errance + évitement seul (F3)
ros2 launch robot_sim demo.launch.py headless:=true            # sans fenêtre Gazebo
ros2 launch robot_sim sim.launch.py                            # simulation seule (F1)
```

Pendant la démo, l'outil **2D Goal Pose** de RViz permet de cliquer une nouvelle cible sur la carte : le robot change de destination immédiatement.

### Sans ROS : simulateur 2D

```bash
pip install matplotlib pillow
python3 tools/sim2d.py                          # animation
python3 tools/sim2d.py --goal 4.5 1.8
python3 tools/sim2d.py --save media/sim2d.gif   # export GIF + PNG
```

---

## Architecture

### Nœuds et topics

```mermaid
flowchart LR
    subgraph GZ["Gazebo Harmonic"]
        DD["DiffDrive<br/>plugin"]
        LID["gpu_lidar<br/>360°"]
        JSP["JointState<br/>publisher"]
    end

    BR(["ros_gz_bridge<br/>parameter_bridge"])

    subgraph PKG["paquet robot_sim"]
        LM["lidar_monitor<br/><i>F2</i>"]
        GF["goal_follower<br/><i>F3 + F4</i>"]
        OA["obstacle_avoider<br/><i>F3, mode avoid</i>"]
        TR["trajectory_recorder"]
    end

    RSP["robot_state_publisher"]
    RV["RViz 2"]

    DD -- odom, tf --> BR
    LID -- scan --> BR
    JSP -- joint_states --> BR

    BR -- /scan --> LM & GF & OA
    BR -- /odom --> GF & TR
    BR -- /joint_states --> RSP
    BR -- /tf --> RV

    GF -- /cmd_vel --> BR
    OA -. /cmd_vel .-> BR
    BR -- cmd_vel --> DD

    LM -- /nearest_obstacle --> RV
    GF -- /goal_markers --> RV
    TR -- /trajectory --> RV
    RSP -- /robot_description, /tf --> RV
    RV -- /goal_pose --> GF
```

`goal_follower` et `obstacle_avoider` publient tous les deux sur `/cmd_vel`, mais un seul est lancé à la fois (argument `mode`).

### Machine à états de navigation

La logique se trouve dans [`robot_sim/control.py`](src/robot_sim/robot_sim/control.py) (classe `Navigator`). Elle ne dépend pas de ROS, ce qui permet de la tester avec pytest et de la réutiliser dans le simulateur 2D.

```mermaid
stateDiagram-v2
    [*] --> VERS_CIBLE
    VERS_CIBLE --> EVITEMENT : obstacle devant < safe_distance
    EVITEMENT --> DEGAGEMENT : voie libre
    DEGAGEMENT --> EVITEMENT : obstacle devant
    DEGAGEMENT --> VERS_CIBLE : escape_time écoulé
    VERS_CIBLE --> ATTEINT : distance < goal_tolerance
    ATTEINT --> VERS_CIBLE : nouvelle cible (/goal_pose)
```

| État | Commande |
|---|---|
| **VERS_CIBLE** | Contrôleur proportionnel : `ω = k_ang · erreur_cap`, `v = k_lin · distance · cos(erreur_cap)`. Le robot pivote sur place si l'erreur de cap dépasse 0.6 rad. |
| **EVITEMENT** | Le robot tourne du côté le plus dégagé (choisi une seule fois, pour éviter les hésitations) et ralentit proportionnellement à la distance de l'obstacle. |
| **DEGAGEMENT** | Le robot avance tout droit pendant `escape_time` pour dépasser le bord de l'obstacle avant de se réorienter vers la cible. |
| **ATTEINT** | Arrêt. |

Le lidar est découpé en trois secteurs :

```mermaid
flowchart LR
    S["/scan<br/>360 mesures"] --> F["avant<br/>±46°"] & L["gauche<br/>46° → 92°"] & R["droite<br/>−92° → −46°"]
    F --> D{"min(avant)"}
    D -- "> 0.70 m" --> GO["voie libre"]
    D -- "0.35 – 0.70 m" --> SLOW["ralentir + tourner"]
    D -- "< 0.35 m" --> STOP["pivoter sur place"]
```

### Arbre des repères (TF)

```mermaid
flowchart TD
    odom --> base_footprint --> base_link
    base_link --> left_wheel & right_wheel & caster & lidar_link
```

`odom → base_footprint` est publié par le plugin DiffDrive de Gazebo, et les autres transformations par `robot_state_publisher`.

---

## Nœuds

| Nœud | Exigence | Entrées | Sorties | Rôle |
|---|---|---|---|---|
| `lidar_monitor` | F2 | `/scan` | `/nearest_obstacle` (PointStamped), `/obstacle_distance` (Float32) | Trouve l'obstacle le plus proche (distance et angle) et affiche un avertissement en dessous de `warn_distance`. |
| `obstacle_avoider` | F3 | `/scan` | `/cmd_vel`, `/robot_state` | Évitement réactif pur : avancer, contourner ou s'arrêter. |
| `goal_follower` | F3 + F4 | `/odom`, `/scan`, `/goal_pose` | `/cmd_vel`, `/robot_state`, `/goal_distance`, `/goal_markers` | Rejoint la cible en évitant les obstacles et affiche la cible et l'état dans RViz. |
| `trajectory_recorder` | — | `/odom` | `/trajectory` (Path) | Trace le chemin parcouru. |

Les paramètres sont réunis dans [config/params.yaml](src/robot_sim/config/params.yaml) :

| Paramètre | Défaut | Effet |
|---|---|---|
| `goal_x`, `goal_y` | 5.0, 0.0 | Cible (repère `odom`) |
| `goal_tolerance` | 0.15 m | Distance à laquelle la cible est considérée comme atteinte |
| `k_linear`, `k_angular` | 0.5, 1.5 | Gains du contrôleur proportionnel |
| `max_linear_speed`, `max_angular_speed` | 0.3 m/s, 1.0 rad/s | Saturations |
| `safe_distance` | 0.7 m | Seuil de déclenchement de l'évitement |
| `stop_distance` | 0.35 m | En dessous, le robot pivote sur place |
| `front_half_angle` | 0.8 rad | Demi-ouverture du secteur avant |
| `escape_time` | 1.5 s | Durée de la phase de dégagement |

---

## Le robot et le monde

- **Robot** ([urdf/robot.urdf.xacro](src/robot_sim/urdf/robot.urdf.xacro)) : châssis de 40 × 30 cm, deux roues motrices (rayon 8 cm, entraxe 34 cm), une roue folle et un lidar `gpu_lidar` de 360 mesures, portée 0.12–8 m, à 10 Hz, avec un bruit gaussien de 1 cm.
- **Monde** ([worlds/obstacles.sdf](src/robot_sim/worlds/obstacles.sdf)) : une arène fermée de 7.5 × 6 m. Trois obstacles (deux boîtes et un cylindre) sont placés entre le départ (0, 0) et la cible (5, 0).
- **Pont** ([config/bridge.yaml](src/robot_sim/config/bridge.yaml)) : `/cmd_vel` va de ROS vers Gazebo, et `/odom`, `/scan`, `/tf`, `/joint_states`, `/clock` vont de Gazebo vers ROS.

---

## Structure du dépôt

```
Robot_ROS2_simulation/
├── src/robot_sim/               # paquet ROS 2 (ament_python)
│   ├── robot_sim/
│   │   ├── control.py           # logique pure : géométrie, contrôleurs, Navigator
│   │   ├── lidar_monitor.py     # F2
│   │   ├── obstacle_avoider.py  # F3
│   │   ├── goal_follower.py     # F4
│   │   └── trajectory_recorder.py
│   ├── launch/
│   │   ├── sim.launch.py        # Gazebo + robot + pont (F1)
│   │   └── demo.launch.py       # tout en une commande (F5)
│   ├── urdf/robot.urdf.xacro
│   ├── worlds/obstacles.sdf
│   ├── config/                  # bridge.yaml, params.yaml
│   ├── rviz/robot_sim.rviz
│   ├── test/test_control.py
│   ├── package.xml
│   └── setup.py
├── tools/sim2d.py               # simulateur 2D sans ROS
├── scripts/
│   ├── install_ros2_jazzy.sh
│   └── record_demo.sh           # F6
└── media/                       # GIF et captures
```

---

## Commandes utiles

```bash
# Tester F1 à la main : piloter le robot au clavier
ros2 launch robot_sim sim.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Lancer un nœud seul
ros2 run robot_sim lidar_monitor

# Observer les topics
ros2 topic echo /obstacle_distance
ros2 topic echo /robot_state
ros2 topic hz /scan

# Graphe des nœuds
ros2 run rqt_graph rqt_graph

# Envoyer une cible sans RViz
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 4.5, y: -2.0}}}"
```

## Tests

```bash
colcon test --packages-select robot_sim && colcon test-result --verbose
# ou directement :
cd src/robot_sim && python3 -m pytest test/
```

Les tests couvrent la logique de navigation : normalisation d'angle, détection de l'obstacle le plus proche, secteurs lidar, commandes d'évitement et de suivi, et transitions de la machine à états.

## Enregistrer la vidéo (F6)

```bash
# Terminal 1
ros2 launch robot_sim demo.launch.py
# Terminal 2 : produit media/demo.mp4 et media/demo.gif
./scripts/record_demo.sh
```

Gazebo propose aussi son propre enregistreur vidéo (menu ⋮ → *Video recorder*).

---

## Critères de réussite

| Critère | Statut |
|---|---|
| Le robot atteint la cible | ✅ (en simulation 2D, 31 s) |
| Au moins deux obstacles évités | ✅ trois obstacles sur le trajet |
| Aucune collision | ✅ dégagement minimal de 0.33 m (rayon du robot : 0.22 m) |
| Démo lancée par une seule commande | ✅ `ros2 launch robot_sim demo.launch.py` |

## Pistes d'extension

- Cartographie avec **SLAM Toolbox**
- Navigation avec **Nav2** (planificateur global et contrôleur local)
- Passage sur le robot réel **VAB-Smart** : seuls le pont Gazebo et l'URDF changent, les nœuds restent identiques.

## Licence

MIT
