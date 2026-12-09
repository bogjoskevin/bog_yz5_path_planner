# `bog_yz5_path_planner` package
ROS 2 python package. [![Static Badge](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)

A projekt célja egy kétdimenziós rács-alapú környezetben működő útvonaltervező algoritmus megvalósítása.
A program lényege, hogy egy akadályos környezetben eljuttassa a robotot a kezdőpontból a célba. Kiszámolja a leggyorsabb kikerülő utat, a folyamatot és a kész útvonalat pedig RViz2-ben rajzolja ki.

A package három node-ból áll:
- A `/grid_map_node` egy 20x20-as (0.5 m felbontású) akadálytérképet publikál a `/map` (`nav_msgs/OccupancyGrid`) topicban. Három előre definiált pálya közül lehet választani (`maze`, `simple`, `slalom`).
- Az `/astar_planner_node` 8-irányú A* (A-star) keresőalgoritmust futtat sarokvágás-védelemmel és fal melletti enyhe biztonsági büntetőköltséggel. A kész útvonalat a `/planned_path` (`nav_msgs/Path`), a keresési folyamatot és a start/cél pontokat pedig a `/explored_markers` (`visualization_msgs/MarkerArray`) topicban jeleníti meg. RViz2-ből interaktívan új start (`/initialpose`) és cél (`/goal_pose`) is megadható.
- A `/robot_sim_node` végigvezeti a robotot a tervezett útvonalon, közben hirdeti a `map -> base_link` TF2 transzformációt, valamint a `/robot_pose` és `/robot_marker` topicokat.

## Packages and build

It is assumed that the workspace is `~/ros2_ws/`.

### Clone the package
```bash
cd ~/ros2_ws/src
git clone https://github.com/bogjoskevin/bog_yz5_path_planner.git
```

### Build ROS 2 package
```bash
cd ~/ros2_ws
colcon build --packages-select bog_yz5_path_planner --symlink-install
```

<details>
<summary> Don't forget to source before ROS commands.</summary>

```bash
source ~/ros2_ws/install/setup.bash
```
</details>

### Launch with RViz2
```bash
ros2 launch bog_yz5_path_planner planner.launch.py
```

Másik pálya indítása (`simple`, `maze`, `slalom`):
```bash
ros2 launch bog_yz5_path_planner planner.launch.py map_preset:=slalom
```

RViz2 nélkül (csak a node-ok):
```bash
ros2 launch bog_yz5_path_planner planner.launch.py use_rviz:=false
```

### Interaktív használat RViz2-ben
1. A felső eszköztáron a **2D Pose Estimate** gombbal új kezdőpozíció adható meg a pályán (`/initialpose`).
2. A **2D Goal Pose** gombbal új célpont jelölhető ki (`/goal_pose`), mire a tervező újraszámolja az utat és a robot elindul felé.

## Vizualizáció (RViz2)

![RViz2 A* útvonaltervezés](img/rviz_demo.png)

## Graph

```mermaid
graph LR;

map_node([ /grid_map_node]):::red --> map_topic[ /map<br/>nav_msgs/OccupancyGrid]:::light
map_topic --> planner([ /astar_planner_node]):::red

rviz_start[ /initialpose<br/>geometry_msgs/PoseWithCovarianceStamped]:::white --> planner
rviz_goal[ /goal_pose<br/>geometry_msgs/PoseStamped]:::white --> planner

planner --> path_topic[ /planned_path<br/>nav_msgs/Path]:::light
planner --> marker_topic[ /explored_markers<br/>visualization_msgs/MarkerArray]:::light

path_topic --> sim([ /robot_sim_node]):::red
sim --> tf_topic[ /tf<br/>map -> base_link]:::dark
sim --> robot_marker[ /robot_marker<br/>visualization_msgs/Marker]:::light
sim --> robot_pose[ /robot_pose<br/>geometry_msgs/PoseStamped]:::light

classDef light fill:#34aec5,stroke:#152742,stroke-width:2px,color:#152742
classDef dark fill:#152742,stroke:#34aec5,stroke-width:2px,color:#34aec5
classDef white fill:#ffffff,stroke:#152742,stroke-width:2px,color:#152742
classDef red fill:#ef4638,stroke:#152742,stroke-width:2px,color:#fff
```

## AI használat
A fejlesztés során GitHub Copilot / AI eszközök nyújtottak kisebb segítséget a ROS 2 sablonok és a dokumentáció összeállításában, az algoritmus paraméterezése és a tesztelés saját környezetben történt.
