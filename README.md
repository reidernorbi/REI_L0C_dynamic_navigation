# `rei_l0c_dynamic_navigation`

[![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-34aec5)](https://docs.ros.org/en/humble/)
[![C++17](https://img.shields.io/badge/C++-17-00599C)](https://isocpp.org/)
[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)

Széchenyi István Egyetem – **Autonóm járművek és robotok programozása** nagy féléves projekt.  
A csomag egy C++ (`rclcpp`) alapú ROS 2 navigációs rendszert valósít meg Gazebo szimulációs környezetben. A feladat célja, hogy egy TurtleBot3 Waffle robot autonóm módon eljusson az **A kezdőpontból `(-3.5, 0.0)` a B célállomásba `(3.5, 0.0)`**, majd visszatérjen a kiindulási helyére, miközben valós időben érzékeli és prediktív módon kikerüli a pályán keresztben mozgó **dinamikus akadályokat**.

---

## Rendszerarchitektúra

A projekt két saját fejlesztésű C++ csomópontra (`obstacle_mover_node`, `dynamic_nav_node`), egy egyedi Gazebo világra, valamint egy dinamikus környezetre optimalizált Nav2 konfigurációra épül:

```mermaid
graph TD
    subgraph Gazebo["Gazebo Szimuláció"]
        W["dynamic_obstacles.world"] --> LIDAR["/scan LaserScan"]
        W --> ODOM["/odom Odometria"]
        OBS["obstacle_mover_node<br/>C++ Twist Publisher"] -->|"/obstacle_1..3/cmd_vel"| W
    end

    subgraph Nav2["Nav2 Stack"]
        MAP["map_server & AMCL<br/>arena_map.yaml"] --> TF["TF2: map -> odom -> base_link"]
        LIDAR --> CM["Local & Global Costmap<br/>10 Hz raytrace clearing"]
        CM --> PLAN["Navfn A* & DWB Local Planner"]
        PLAN -->|"/cmd_vel"| W
    end

    subgraph Control["Vezérlő Logika"]
        NAV_CLIENT["dynamic_nav_node<br/>C++ Action Client"] <-->|"/navigate_to_pose"| PLAN
    end
```

### Főbb komponensek
* **`worlds/dynamic_obstacles.world`:** 10 × 8 m-es zárt aréna két statikus oszloppal és három darab `libgazebo_ros_planar_move.so` pluginnal felszerelt mozgó hengerrel.
* **`src/obstacle_mover_node.cpp`:** Szinuszos sebességprofillal mozgatja a három akadályt az Y tengely mentén, folyamatosan keresztezve a robot útvonalát.
* **`config/nav2_dynamic_params.yaml`:** Nagy frissítési frekvenciájú (`10 Hz`) `local_costmap` agresszív *raytrace* törléssel, hogy a mozgó hengerek ne hagyjanak „szellemfalakat” a költségtérképen, valamint finomhangolt DWB lokális tervező.
* **`src/dynamic_nav_node.cpp`:** Saját C++ Action Client (`nav2_msgs::action::NavigateToPose`), amely aszinkron módon küldi a célpontokat, 2 másodpercenként naplózza a hátralévő távolságot, és elakadás esetén automatikus újrapróbálkozást hajt végre.

---

## Telepítés és fordítás

### Szükséges csomagok telepítése (Ubuntu 22.04 + ROS 2 Humble)
```bash
sudo apt update
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-turtlebot3-gazebo
```

### Repozitórium klónozása és fordítása
```bash
mkdir -p ~/ajr_ws/src
cd ~/ajr_ws/src
git clone [https://github.com/reidernorbi/REI_L0C_dynamic_navigation.git](https://github.com/reidernorbi/REI_L0C_dynamic_navigation.git) rei_l0c_dynamic_navigation
cd ~/ajr_ws
colcon build --packages-select rei_l0c_dynamic_navigation --symlink-install
source ~/ajr_ws/install/setup.bash
```

---

## Futtatás

A teljes szimuláció, a Nav2 navigációs rendszer, az RViz2 vizualizáció és az autonóm küldetésvezérlő egyetlen paranccsal elindítható:

```bash
ros2 launch rei_l0c_dynamic_navigation dynamic_nav.launch.py
```

### Opcionális indítási paraméterek
| Paraméter | Alapértelmezett érték | Leírás |
| :--- | :---: | :--- |
| `goal_b_x` | `3.5` | A B célállomás X koordinátája [m] |
| `goal_b_y` | `0.0` | A B célállomás Y koordinátája [m] |
| `obstacle_speed` | `0.45` | A dinamikus akadályok maximális sebessége [m/s] |
| `use_rviz` | `true` | RViz2 felület automatikus indítása (`true`/`false`) |

Példa egyedi paraméterekkel történő indításra:
```bash
ros2 launch rei_l0c_dynamic_navigation dynamic_nav.launch.py obstacle_speed:=0.55 goal_b_y:=1.5
```

---

## Kiemelt megoldások (Kódrészletek)

### 1. Dinamikus akadályok valós idejű törlése a Costmap-ből (`config/nav2_dynamic_params.yaml`)
A mozgó akadályok kikerüléséhez a LiDAR sugarai azonnal törlik a már elhagyott cellákat (`clearing: True`, `raytrace_max_range: 4.5`), miközben a DWB tervező emelt akadály-büntetéssel (`BaseObstacle.scale: 0.06`) számol:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 10.0
      publish_frequency: 5.0
      rolling_window: true
      resolution: 0.05
      robot_radius: 0.22
      obstacle_layer:
        plugin: "nav2_costmap_2d::ObstacleLayer"
        enabled: True
        observation_sources: scan
        scan:
          topic: /scan
          clearing: True
          marking: True
          data_type: "LaserScan"
          raytrace_max_range: 4.5
          obstacle_max_range: 4.0
```

### 2. C++ Action Client eredmény- és hibakezelés (`src/dynamic_nav_node.cpp`)
A vezérlő node a Nav2 visszajelzései alapján lépteti a küldetési pontokat (B célpont -> A kiindulási pont), és dinamikus elakadás (`ABORTED`) esetén automatikus újrapróbálkozást hajt végre:

```cpp
void resultCallback(const GoalHandleNavigateToPose::WrappedResult & result)
{
  goal_active_ = false;
  const double elapsed = (this->now() - mission_start_time_).seconds();

  switch (result.code) {
    case rclcpp_action::ResultCode::SUCCEEDED:
      RCLCPP_INFO(
        this->get_logger(),
        "SIKER: %s elerve %.1f masodperc alatt!",
        waypoints_[current_wp_idx_].name.c_str(), elapsed);
      retry_count_ = 0;
      current_wp_idx_++;
      sendNextWaypoint();
      break;

    case rclcpp_action::ResultCode::ABORTED:
      retry_count_++;
      if (retry_count_ <= this->get_parameter("max_retries").as_int()) {
        RCLCPP_WARN(
          this->get_logger(),
          "Navigacio megszakadt (dinamikus akadaly miatt). Ujraprobalas (%d/%ld)...",
          retry_count_, this->get_parameter("max_retries").as_int());
        sendNextWaypoint();
      }
      break;
  }
}
```

---

## Működés közbeni képek

| Gazebo szimulációs környezet | RViz2 dinamikus útvonaltervezés |
| :---: | :---: |
| ![Gazebo Arena](img/gazebo_arena.png) | ![RViz Navigation](img/rviz_navigation.png) |

---

## Hivatkozások és AI használat

* **AI nyilatkozat:** A dokumentáció, a konfigurációs fájlok és a C++ forráskódok elkészítése a Gemini segítségével történt.
* **Alap csomagstruktúra:** [sze-info/ros2_cpp_template](https://github.com/sze-info/ros2_cpp_template)
* **Szimulációs robotmodell és navigációs stack:** [ROBOTIS-GIT/turtlebot3_simulations](https://github.com/ROBOTIS-GIT/turtlebot3_simulations) és [ros-planning/navigation2](https://github.com/ros-planning/navigation2)
