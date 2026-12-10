# `end_of_term` — ROS 2 Humble 智慧型機器人期末專案（說明與修改驗證紀錄）

- **日期**：2026-12-10
- **作業環境**：Ubuntu Linux / ROS 2 Humble / Gazebo Classic 11 / `TURTLEBOT3_MODEL=waffle`
- **工作空間**：`/home/es912/Downloads/End of Term`
- **套件路徑**：`src/end_of_term/`
- **參考來源**：`ros1_backup/`（ROS 1 `finial_pkg`、`open_html`）與 `~/ros2_ws/src/test_pkg`（皆僅參考，未做任何異動）

---

## 一、專案功能總覽（對應簡報第 1～9 頁）

1. **修改場域與 SLAM 建圖（簡報第 3、4、9 頁）**：複製並修改 `turtlebot3_gazebo` 的 `turtlebot3_house.launch.py` 與 `.world`，封閉下方庭院圍牆並新增 5 組自訂障礙物，於 Gazebo 中以 `slam_toolbox` 實際巡航掃描重建 `end_of_term_house` 地圖。
2. **鍵盤控制（簡報第 4 頁）**：提供三種無縫鍵盤控制方式：
   - **Web HMI 瀏覽器直接鍵盤控制**：在網頁內直接按 `WASD` 或 `↑↓←→` 方向鍵移動（支援斜向組合鍵，自動切入 `TELEOP`），按 `Space` / `X` 急停。
   - **自動彈出專屬鍵盤控制終端機**：啟動 `end_of_term.launch.py` 時自動開啟 `gnome-terminal` 執行 `end_of_term_teleop.py`（支援 `WASD`/方向鍵、房間 `1~9`/`0`、模式 `o/t/v/c`、演算法 `p/g`）。
   - **獨立終端機節點**：`ros2 run end_of_term end_of_term_teleop.py` 或 `ros2 run end_of_term end_of_term_navigation`（兩者皆支援方向鍵並自動切入 `TELEOP`）。
3. **基礎定位 AMCL 與三視角方向一致（簡報第 5 頁）**：整合 `nav2_amcl` 粒子濾波定位與自動初始姿態 `(-3.0, 1.0, 0.0)`；並統一校準 **Web HMI、RViz2（`TopDownOrtho Angle: 0`）、Gazebo（`<pose>0 -0.2 17.5 0 1.56 1.5708</pose>`）** 三者地圖方向為 **`+X` 向右、`+Y` 向上**。
4. **自主導航與進階演算法即時切換（簡報第 6、8 頁）**：透過自訂動態 Behavior Tree（`behavior_trees/end_of_term_nav_to_pose.xml`）與整合參數檔（`param/end_of_term_waffle.yaml`），在**同一個 launch** 同時載入：
   - **全域路徑規劃**：**A\***（`AStar`, `use_astar: true`）與 **Dijkstra**（`Dijkstra`, `use_astar: false`）
   - **區域避障與控制**：**DWB 動態避障**（`DWB`）與 **Regulated Pure Pursuit 前視點追蹤**（`PurePursuit`）
   - 可由 Web HMI 按鈕、終端機按鍵或 Topic **不斷線即時切換，免重啟 launch**。
5. **系統整合啟動（簡報第 7 頁）**：單一指令 `ros2 launch end_of_term end_of_term.launch.py` 同時啟動修改版 Gazebo 場域、Nav2（含雙規劃器＋雙控制器）、AMCL、房間導航節點、Robot 2 跟隨、Robot 3 自主繞路交會、Web HMI、鍵盤控制視窗與 RViz2。
6. **房間指令控制（簡報第 7 頁）**：支援輸入房間編號 `1~9` 與全屋巡檢 `0`，透過 Nav2 `NavigateToPose` 非同步 Action 導航，並以 JSON 格式即時發佈狀態至 `/end_of_term/status`。
7. **多機器人互動與差異化外型（簡報第 9 頁：Leader–Follower ＋ 雙向交會／避障）**：
   - **Robot 1（Leader）**：預設深灰 Waffle，負責 Nav2 房間導航與鍵盤控制。
   - **Robot 2（Follower）**：自訂青藍色底盤＋橘色輪胎與頂部警示燈（`models/end_of_term_follower`），於 `/robot_2` 命名空間進行 TF2 跟隨與三扇區 LiDAR 避障。
   - **Robot 3（Patrol 雙向交會機器人）**：自訂翠綠色底盤＋亮黃綠輪胎與頂部警示燈（`models/end_of_term_patrol`），於 `/robot_3` 命名空間沿 19 個航點在主走道、客廳與庭院持續自主繞路巡航；偵測前方他車進入 `1.25 m` 內時自動觸發**靠右交會繞行／禮讓避障（`PASSING_MEETING`）**，與 Robot 1/2 完整呈現雙向交會避障。
8. **Web-based HMI 儀表板（簡報第 9 頁）**：整合 `rosbridge_websocket`（`:9090`）與靜態網頁伺服器（預設 `:8088`），於瀏覽器即時顯示 `/map` 佔據網格地圖、`/plan` 全域路徑、三台機器人位置與雙向交會黃圈提示、可點擊地圖房間標記、演算法即時切換按鈕、模式切換、Robot 2/3 獨立開關、瀏覽器 WASD/方向鍵與滑鼠搖桿控制及事件紀錄。

---

## 二、快速開始與常用啟動指令

### 編譯與載入環境

```bash
cd "/home/es912/Downloads/End of Term"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select end_of_term
source install/setup.bash
export TURTLEBOT3_MODEL=waffle
```

### 1. 一鍵啟動完整期末系統（三機器人 + A*/Dijkstra + DWB/Pure Pursuit + Web HMI + 鍵盤視窗 + RViz2）

```bash
ros2 launch end_of_term end_of_term.launch.py
```

啟動後：
- 開啟瀏覽器 **`http://localhost:8088/`**：可點擊房間導航、即時切換 **DWB ↔ Regulated Pure Pursuit** 與 **A\* ↔ Dijkstra**、啟停 Robot 2 跟隨／Robot 3 巡航，並直接按鍵盤 **`WASD` / 方向鍵** 控制移動（`Space` 急停）。
- 同時桌面會自動彈出 **`end_of_term Keyboard Teleop`** 終端機視窗，可直接於終端機按 `WASD` / 方向鍵或數字鍵 `1~9` 操控。

常用啟動參數：
- `controller:=dwb` 或 `controller:=rpp`（設定啟動時預設控制器，啟動後仍可於網頁隨時切換）
- `enable_robot_2:=true|false`（預設 `true`，跟隨機器人）
- `enable_robot_3:=true|false`（預設 `true`，自主繞路雙向交會機器人）
- `open_teleop_terminal:=true|false`（預設 `true`，桌面模式下自動開鍵盤視窗）
- `enable_web:=true|false`（預設 `true`）
- `http_port:=8088`（預設 `8088`；若埠號被佔用會自動順延嘗試 `8088~8098`）
- `open_rviz:=true|false`（預設 `true`）
- `headless:=true|false`（預設 `false`）

### 2. 環境建圖模式（SLAM Toolbox，簡報第 4 頁）

```bash
# 終端機 1：啟動修改版 Gazebo 房屋 + SLAM Toolbox + RViz2
ros2 launch end_of_term end_of_term_slam.launch.py

# 終端機 2：以鍵盤遙控掃描建圖
ros2 run turtlebot3_teleop teleop_keyboard

# 終端機 3：建圖完成後存檔
ros2 run nav2_map_server map_saver_cli -f "/home/es912/Downloads/End of Term/src/end_of_term/map/end_of_term_house"
```

### 3. 單獨啟動各模組

```bash
# 僅啟動修改後的 Gazebo House 場景與 Leader 機器人
ros2 launch end_of_term end_of_term_house.launch.py

# 僅啟動統一版 Nav2（同時載入 A*/Dijkstra 與 DWB/PurePursuit）+ AMCL + Map Server + RViz2
ros2 launch end_of_term end_of_term_nav2.launch.py

# 僅啟動 Web HMI（HTTP :8088 + rosbridge :9090）
ros2 launch end_of_term end_of_term_web.launch.py

# 單獨啟動沿牆避障 + 地圖展示
ros2 launch end_of_term end_of_term_wall_follower.launch.py

# 於獨立終端機啟用鍵盤模式操作房間導航節點（啟動主檔時可加 enable_navigation_node:=false）
ros2 run end_of_term end_of_term_navigation
```

---

## 三、房間座標、快捷鍵與 Topic 控制對照

### 房間座標表（`/room_num`，`std_msgs/msg/Int32`）

| 房間編號 | 名稱 | 目標座標 `(x, y, yaw)` |
| :---: | :--- | :--- |
| `1` | Storage（左下儲藏室） | `(-6.30, -2.20, 0.00)` |
| `2` | Bedroom（左上臥室） | `(-6.10, 3.00, 0.00)` |
| `3` | Living North（客廳北側） | `(-2.60, 4.00, 0.00)` |
| `4` | East Hall（右上大廳） | `(6.30, 2.00, 3.14)` |
| `5` | Study（中央書房） | `(1.10, 3.20, -1.57)` |
| `6` | Dining（右下餐廳） | `(5.80, -1.30, -1.57)` |
| `7` | Courtyard East（東南庭院） | `(2.80, -2.80, 3.14)` |
| `8` | Courtyard West（西南庭院） | `(-2.20, -3.60, 0.00)` |
| `9` | Living Hub（客廳起點） | `(-3.00, 1.00, 0.00)` |
| `0` | Patrol Tour（全屋巡檢） | 依序導航 `2 → 3 → 5 → 4 → 6 → 7 → 8 → 9` |

### 終端機快捷鍵（獨立執行 `end_of_term_navigation` 時）
- 模式切換：`o`（AUTO）、`t`（TELEOP）、`v`（WALL_FOLLOW）、`x`（急停）、`c`（取消導航）、`q`（結束）
- 演算法即時切換：`p`（切換 `DWB` ↔ `PurePursuit`）、`g`（切換 `AStar` ↔ `Dijkstra`）
- 手動移動（TELEOP）：`w` / `s`（前進/後退）、`a` / `d`（左轉/右轉）
- 房間導航（AUTO）：`1`～`9`（指定房間）、`0`（全屋巡檢）

### ROS 2 Topic 指令範例

```bash
# 導航至 Room 4（若不在 AUTO 模式會自動切換）
ros2 topic pub --once /room_num std_msgs/msg/Int32 "{data: 4}"

# 切換控制模式：'o'=AUTO, 't'=TELEOP, 'v'=WALL_FOLLOW, 'c'=取消導航, 'x'=急停
ros2 topic pub --once /mode std_msgs/msg/String "{data: 'v'}"

# 即時切換區域控制器（DWB / PurePursuit）與全域規劃器（AStar / Dijkstra），免重啟 launch
ros2 topic pub --once /end_of_term/select_controller std_msgs/msg/String "{data: 'PurePursuit'}"
ros2 topic pub --once /end_of_term/select_planner std_msgs/msg/String "{data: 'AStar'}"

# 開關 Robot 2 跟隨 / Robot 3 自主繞路巡航
ros2 topic pub --once /robot_2/follow_enable std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /robot_3/patrol_enable std_msgs/msg/Bool "{data: false}"

# 查看即時 JSON 導航狀態與 Robot 3 雙向交會狀態
ros2 topic echo /end_of_term/status
ros2 topic echo /robot_3/status
```

---

## 四、架構整合與命名改寫對照（ROS 1 / `test_pkg` → ROS 2 `end_of_term`）

| 來源參考（ROS 1 / `test_pkg`） | 新檔案（`src/end_of_term/`） | 主要改寫與升級內容 |
| :--- | :--- | :--- |
| `finial_pkg/package.xml` + `test_pkg/package.xml` | `package.xml` | 改用 `ament_cmake` format 3，補齊 Nav2、Pure Pursuit、SLAM、rosbridge、tf2 依賴 |
| `finial_pkg/CMakeLists.txt` + `test_pkg/CMakeLists.txt` | `CMakeLists.txt` | 編譯 4 支 C++ 節點，安裝 Python Web Server 與 `behavior_trees`/`launch`/`worlds`/`models`/`map`/`param`/`rviz`/`web` |
| `turtlebot3_house.launch.py` + `myhouse.launch` | `launch/end_of_term_house.launch.py` | 載入修改版 `end_of_term_house.world`，自動附加 `GAZEBO_MODEL_PATH`，支援 `headless` 與預設出生點 `(-3.0, 1.0)` |
| `finial_pkg/map/myhouse.world` + `turtlebot3_house.world` | `worlds/end_of_term_house.world` | 封閉下方庭院圍牆並新增 5 組純 SDF 靜態障礙物（不依賴外部 Fuel 模型下載） |
| `finial_pkg/map/myhouse.{pgm,yaml}` | `map/end_of_term_house.{pgm,yaml}` | 於修改後 Gazebo 場域以 `slam_toolbox` 實際巡航掃描重建並存檔 |
| `finial_pkg/launch/finial.launch` | `launch/end_of_term.launch.py` | 單一整合主檔：修改屋場域 + 雙演算法 Nav2 + AMCL + 房間控制 + Robot 2 跟隨 + Web HMI + RViz2 |
| `test_pkg/launch/navigation2.launch.py` | `launch/end_of_term_nav2.launch.py` | 載入統一參數檔 `end_of_term_waffle.yaml` 並以 `RewrittenYaml` 注入動態 Behavior Tree 路徑 |
| （新增） | `behavior_trees/end_of_term_nav_to_pose.xml` | 加入 `<ControllerSelector>` 與 `<PlannerSelector>`，實現運行期免重啟即時切換演算法 |
| `test_pkg/param/humble/waffle.yaml` | `param/end_of_term_waffle.yaml`（另保留獨立對照檔 `*_dwb.yaml`、`*_rpp.yaml`） | 升級為 Humble `nav2_bringup` 正式架構（`behavior_server`、`smoother_server`、`velocity_smoother`），同時載入 `AStar`/`Dijkstra` 與 `DWB`/`PurePursuit` |
| （新增） | `launch/end_of_term_slam.launch.py`、`param/end_of_term_slam.yaml` | 一鍵啟動修改屋場域 + `slam_toolbox`（針對 Waffle LDS 3.5m 雷達調校）+ RViz2 |
| `open_html/launch/html.launch` | `launch/end_of_term_web.launch.py` | 啟動 ROS 2 `rosbridge_websocket` (`:9090`)、`rosapi_node` 與 HTTP Server (`:8088`) |
| `test_pkg/launch/wall_follower_with_map.launch.py` | `launch/end_of_term_wall_follower.launch.py` | 改用 `end_of_term_house` 地圖與 `end_of_term_wall_follower` 節點 |
| `finial_pkg` / `test_pkg` `multi_goal_navigation.cpp` | `src/end_of_term_navigation.cpp` | 移植至 ROS 2 `rclcpp_action` (`NavigateToPose`)，整合房間 `1~9`、全屋巡檢 `0`、三模式切換、QoS 演算法中繼與 JSON 遙測 |
| `finial_pkg/src/tf_follower.cpp` + `turtle_tf2_listener.cpp` | `src/end_of_term_follower.cpp` | 移植至 `tf2_ros`，升級三扇區避障與 Leader 自身回波過濾，新增 `/robot_2/follow_enable` 開關 |
| `test_pkg/src/wall_follower.cpp` | `src/end_of_term_wall_follower.cpp` | 改用 `SensorDataQoS()` 與左右距離判斷轉向 |
| `test_pkg/src/turtlebot3_tf_monitor.cpp` | `src/end_of_term_tf_monitor.cpp` | 參數化 `target_frame` 與 `source_frame` |
| `open_html/scripts/http_server_node.py` | `scripts/end_of_term_web_server.py` | 支援優雅關閉（SIGINT/SIGTERM）、no-cache 標頭與埠號佔用自動順延 |
| `open_html/web/index_a.html` | `web/index.html` | 升級為完整 Robot Dashboard（即時 `/map`、`/plan`、Leader/Follower、可點擊房間、演算法即時切換、手動方向鍵與日誌） |
| （新增） | `models/end_of_term_follower/model.{sdf,config}` | 客製化青藍底盤＋橘色輪胎與頂部警示燈 `robot_2`，獨立命名空間 `/robot_2` 避免 TF 衝突 |
| （新增） | `models/end_of_term_patrol/model.{sdf,config}`、`src/end_of_term_patrol.cpp` | 第 3 台翠綠色自主繞路巡航機器人 `robot_3`，19 航點循環巡航＋靠右交會避讓實現雙向交會 |
| （新增） | `scripts/end_of_term_teleop.py` | 獨立互動式鍵盤控制視窗（支援 `WASD`/方向鍵/房間 `1~9`/演算法切換，與主 launch 自動整合） |

---

## 五、各模組詳細修改內容

### 1. 修改 Gazebo 房屋場域（`worlds/end_of_term_house.world`）
以官方 `/opt/ros/humble/share/turtlebot3_gazebo/worlds/turtlebot3_house.world` 為基礎，保留原有房屋與家具模型，新增 7 個內嵌 SDF 靜態模型：

| 模型名稱 | 類型與尺寸 (m) | 擺放位置 `(x, y, z, yaw)` | 設計目的 |
| :--- | :--- | :--- | :--- |
| `end_of_term_boundary_wall_west` | 圍牆 Box `0.2 × 1.2 × 1.0` | `(-5.15, -4.46, 0.50, 0)` | 銜接左側牆體並封閉左下庭院缺口 |
| `end_of_term_boundary_wall_south` | 圍牆 Box `10.1 × 0.2 × 1.0` | `(-0.12, -5.00, 0.50, 0)` | 封閉原房屋下方開放空間，形成完整庭院 |
| `end_of_term_obstacle_crate_west` | 木箱 Box `0.65 × 0.65 × 0.65` | `(-2.00, -2.00, 0.325, 0)` | 延續 ROS 1 `my_box`，庭院西側障礙物 |
| `end_of_term_obstacle_table_barrier` | 隔板 Box `1.20 × 0.25 × 0.75` | `(1.50, -2.00, 0.375, 1.5708)` | 延續 ROS 1 `my_table`，庭院東側直向隔板 |
| `end_of_term_obstacle_crate_south` | 斜木箱 Box `0.55 × 0.55 × 0.55` | `(-0.20, -3.50, 0.275, 0.35)` | 新增南側斜角障礙物，增加繞行挑戰 |
| `end_of_term_obstacle_living_pillar` | 橘色圓柱 `r=0.22, h=0.85` | `(-0.95, 3.55, 0.425, 0)` | 新增客廳北側立柱障礙物 |
| `end_of_term_obstacle_east_barrier` | 黃色路障 Box `0.85 × 0.22 × 0.65` | `(3.80, 1.15, 0.325, 0)` | 新增東側大廳通道障礙物，凸顯路徑規劃繞障 |

### 2. SLAM 地圖重建（`map/end_of_term_house.{pgm,yaml}`）
- 啟動 `end_of_term_slam.launch.py`，於 Gazebo 中巡航覆蓋全屋所有房間、封閉庭院圍牆及 5 組新增障礙物，最後回到起點 `(-3.0, 1.0)` 旋轉 360° 完成閉環。
- 以 `ros2 run nav2_map_server map_saver_cli` 存檔，成果規格：`299 × 209 @ 0.05 m/pixel`、`origin: [-7.46, -5.07, 0]`，牆面筆直且座標與 Gazebo 世界原點直接對齊。

### 3. 核心 C++ 節點改良
- **`src/end_of_term_navigation.cpp`**：
  - 修正 ROS 1 舊版未清除房間編號導致重複送目標的缺陷。
  - `NavigateToPose` 全面非同步化，支援導航中途取消（`c`）或切換模式（`t`/`v`/`x`）。
  - `WALL_FOLLOW` 改為非阻塞狀態機（`FORWARD` → `BACKWARD` → `ROTATE`），依左右雷達淨空決定轉向。
  - 加入 `isatty(STDIN_FILENO)` 判斷，相容 `ros2 launch` 與獨立終端機執行；`TELEOP` 空閒時不覆蓋 `/cmd_vel`，與 Web 方向鍵共存。
  - 內建演算法切換 QoS 中繼（訂閱 `/end_of_term/select_controller`、`/end_of_term/select_planner`，以 `TRANSIENT_LOCAL` 轉發至 Nav2 的 `/controller_selector`、`/planner_selector`），並於 `/end_of_term/status` 回報 `planner` 與 `controller`。
- **`src/end_of_term_follower.cpp`**：
  - 加入 Leader 自身雷達回波辨識，靠近 Leader 時平順停於 `0.75 m` 安全距而不誤判成牆壁亂轉。
  - 遇到非 Leader 障礙物（`< 0.42 m`）時比較左右側淨空並朝較寬方向避讓。
  - 支援 `/robot_2/follow_enable` (`std_msgs/msg/Bool`) 即時啟停跟隨。

### 4. Nav2 參數與多機器人/網頁細節
- **Costmap 調校**：`robot_radius: 0.22`、`inflation_radius: 0.45`、`cost_scaling_factor: 3.5`，確保能平順通過 `0.9 m` 室內門洞。
- **差異化 `robot_2`**：頂部橘色安全警示燈配置於 LiDAR 掃描平面上方（`z=0.195`）且為純視覺（無碰撞盒），不遮蔽 360° 雷達掃描；外掛全面綁定 `/robot_2` 命名空間與 `robot_2/*` frame。

---

## 六、開發與實測除錯歷程（可直接用於簡報第 11～12 頁）

| 編號 | 發生階段 | 問題現象與原因 | 採取的修正方式 |
| :---: | :--- | :--- | :--- |
| 1 | SLAM 自動建圖 | 第一段巡航航點 `(-0.90, 4.55) → (-0.90, 1.60)` 直線穿過新增圓柱障礙物 `(-0.95, 3.55)`，觸發近距離保護連續跳點。 | 改執行避讓巡航路線繞行圓柱南側，完整跑完 42 個航點並閉環，建出筆直完整的地圖。 |
| 2 | Nav2 端對端測試 | `bt_navigator` 啟動失敗：`Could not load library: libnav2_is_battery_charging_bt_node.so`（本機 Humble 套件實際檔名為 `libnav2_is_battery_charging_condition_bt_node.so`）。 | 核對 `/opt/ros/humble/lib/libnav2_*_bt_node.so` 實際檔名並同步修正所有 Nav2 參數檔。 |
| 3 | Web HMI 啟動測試 | `8080` 埠已被系統開機服務 `webserver.service`（TurtleBot 4 / Create 3 的 `socat TCP-LISTEN:8080 → 192.168.186.2:80` 轉發）佔用。 | 保留系統服務不動，將 Web HMI 預設埠改為 `8088`，並於 `end_of_term_web_server.py` 加入埠號佔用自動遞補機制。 |
| 4 | 多機器人整合 | 官方 `turtlebot3_waffle/model.sdf` 寫死 `odom`、`base_footprint`、`base_scan`，同時生成兩台機器人會發生 TF 衝突。 | 建立專屬命名空間化模型 `models/end_of_term_follower/model.sdf`（`/robot_2` 與 `robot_2/*` frame），並補上 `map → robot_2/odom` 靜態 TF。 |
| 5 | 單一 Launch 演算法切換 | 實測發現 Nav2 `ControllerSelector`/`PlannerSelector` 要求 `TRANSIENT_LOCAL` Durability，若由 `rosbridge_websocket`（`VOLATILE`）直接發佈會產生 QoS 不相容警告。 | 改由 Web HMI 發佈至 `/end_of_term/select_controller` 與 `/end_of_term/select_planner`（`VOLATILE`），由 `end_of_term_navigation` 以 `TRANSIENT_LOCAL` 即時中繼給 Nav2，徹底消除 QoS 警告。 |
| 6 | 三視角方向與鍵盤控制 | Gazebo 俯視相機原 `yaw=0`、RViz2 原 `TopDownOrtho Angle=-1.5758`，導致三者地圖旋轉 90° 不一致；且 `ros2 launch` 斷開 stdin 加上瀏覽器未綁定鍵盤事件導致無法用鍵盤移動。 | 修正 Gazebo 相機為 `<pose>0 -0.2 17.5 0 1.56 1.5708</pose>`、RViz2 `Angle: 0`（三者統一 `+X` 向右、`+Y` 向上）；補上瀏覽器 `WASD`/方向鍵監聽、終端機方向鍵與自動切入 TELEOP，並於 launch 自動彈出 `gnome-terminal` 鍵盤控制視窗。 |

---

## 七、最終實測驗證結果摘要

1. **編譯驗證**：`colcon build --symlink-install --packages-select end_of_term` 零錯誤、零警告通過。
2. **單一 Launch 整合實測（`end_of_term.launch.py`，同時啟用 Gazebo + DWB + PurePursuit + AStar + Dijkstra + Robot 2 + Web HMI）**：
   - Web HMI（`http://127.0.0.1:8088/index.html`）HTTP 200 正常，包含即時演算法切換按鈕；`rosbridge_websocket`（`:9090`）正常連線。
   - Nav2 同時載入 `DWB`、`PurePursuit` 兩款控制器與 `AStar`、`Dijkstra` 兩款規劃器。
   - **第 1 段（AStar + DWB）**：導航至 Room 2 `(-6.10, 3.00)` → `SUCCEEDED`（抵達 `(-5.94, 3.06)`，誤差 `0.176 m`），Robot 2 自動跟隨至 `(-5.21, 2.50)`。
   - **不重啟 launch 即時切換為 `Dijkstra + PurePursuit`**：`/end_of_term/status` 立即同步更新。
   - **第 2 段（Dijkstra + Regulated Pure Pursuit）**：導航至 Room 3 `(-2.60, 4.00)` → `SUCCEEDED`（抵達 `(-2.80, 3.93)`，誤差 `0.208 m`），Robot 2 持續跟隨至 `(-3.67, 3.53)`。
   - 模式切換測試：`v`（`WALL_FOLLOW`）、`t`（`TELEOP`）、`o`（`AUTO`）與 QoS 中繼（`/end_of_term/select_controller` → `/controller_selector` `TRANSIENT_LOCAL`）皆驗證通過。

3. **三機器人鍵盤控制＋自主繞路＋雙向交會實測（`end_of_term.launch.py`）**：
   - 三台機器人（`waffle`、`robot_2`、`robot_3`）同步上線且 `/robot_3/odom`、`/robot_3/scan`、`/robot_3/status` 正常。
   - **鍵盤遙控測試**：切換至 `TELEOP` 發送 `/cmd_vel` 後 Leader 平順前進 `0.525 m` 並準確停止，無任何節點搶佔速度指令；Web HMI 確認已含 `WASD`/方向鍵監聽與 Robot 3 介面。
   - **自主繞路與雙向交會測試**：Robot 3 自 `(2.90, 0.40)` 自主沿主走道向西巡航至客廳，與向東導航前往 Room 7 的 Leader＋Follower 於主走道正面交會（距離 `0.57~0.60 m`），Robot 3 自動觸發 `PASSING_MEETING` 禮讓避障讓雙方無碰撞交會通過後，隨即恢復 `PATROLLING` 繼續西行巡航。

---

## 八、專案新增檔案完整清單（共 32 檔）

- `README.md`（本合併版專案說明與修改驗證紀錄）
- `src/end_of_term/package.xml`
- `src/end_of_term/CMakeLists.txt`
- `src/end_of_term/behavior_trees/end_of_term_nav_to_pose.xml`
- `src/end_of_term/worlds/end_of_term_house.world`
- `src/end_of_term/models/end_of_term_follower/model.config`
- `src/end_of_term/models/end_of_term_follower/model.sdf`
- `src/end_of_term/models/end_of_term_patrol/model.config`
- `src/end_of_term/models/end_of_term_patrol/model.sdf`
- `src/end_of_term/map/end_of_term_house.pgm`
- `src/end_of_term/map/end_of_term_house.yaml`
- `src/end_of_term/param/end_of_term_slam.yaml`
- `src/end_of_term/param/end_of_term_waffle.yaml`
- `src/end_of_term/param/end_of_term_waffle_dwb.yaml`
- `src/end_of_term/param/end_of_term_waffle_rpp.yaml`
- `src/end_of_term/rviz/end_of_term_nav.rviz`
- `src/end_of_term/rviz/end_of_term_slam.rviz`
- `src/end_of_term/src/end_of_term_navigation.cpp`
- `src/end_of_term/src/end_of_term_follower.cpp`
- `src/end_of_term/src/end_of_term_patrol.cpp`
- `src/end_of_term/src/end_of_term_wall_follower.cpp`
- `src/end_of_term/src/end_of_term_tf_monitor.cpp`
- `src/end_of_term/scripts/end_of_term_teleop.py`
- `src/end_of_term/scripts/end_of_term_web_server.py`
- `src/end_of_term/web/index.html`
- `src/end_of_term/web/js/roslib.min.js`
- `src/end_of_term/launch/end_of_term.launch.py`
- `src/end_of_term/launch/end_of_term_house.launch.py`
- `src/end_of_term/launch/end_of_term_slam.launch.py`
- `src/end_of_term/launch/end_of_term_nav2.launch.py`
- `src/end_of_term/launch/end_of_term_web.launch.py`
- `src/end_of_term/launch/end_of_term_wall_follower.launch.py`

---

## 九、AI 協作 Prompt 與指令演進紀錄（對應簡報第 11～12 頁）

本節依時間順序完整保留本專案開發過程中下達給 AI 協作工具（Antigravity CLI）的原始指令（Prompt）、需求確認回覆、對應修改內容與驗證成果，供期末簡報與書面報告直接使用：

### Prompt 1 — 建立 `end_of_term` 套件、修改地圖並完成簡報前 9 頁功能
> 參考之前的ROS1和~/ros2_ws/的內容，完成簡報前9頁的期末專案，package改叫end_of_term，命名邏輯也是。地圖需要修改 ros2 launch turtlebot3_gazebo turtlebot3_house.launch.py 並重建地圖

- **互動需求確認回覆**：
  1. 套件位置：`建在目前資料夾 /home/es912/Downloads/End of Term/src/end_of_term 並在此編譯`
  2. 地圖修改方式：`複製並修改，同時增加障礙物後重建`
- **執行與輸出成果**：
  - 建立 `src/end_of_term/` 完整 ROS 2 Humble 套件（命名全面改為 `end_of_term_*`）。
  - 複製並修改 `turtlebot3_house.launch.py` 與 `.world`，新增 2 面封閉庭院圍牆與 5 組自訂靜態障礙物。
  - 啟動 Gazebo + `slam_toolbox` 實際巡航掃描並閉環重建 `end_of_term_house.{pgm,yaml}`（`299×209 @ 0.05 m/px`）。
  - 實作 `end_of_term_navigation`（Nav2 `NavigateToPose` 房間 `1~9`＋巡檢 `0`＋三模式）、`end_of_term_follower`（差異化青藍底盤＋橘色警示燈 `robot_2` TF2 跟隨與避障）、`end_of_term_wall_follower`、`end_of_term_tf_monitor`，以及支援 A\* / DWB / Regulated Pure Pursuit 的 Nav2 參數與 Web HMI 儀表板。
  - 實測修正 `bt_navigator` 外掛名稱與 `8080` 埠衝突（改 `8088`），完成 DWB（Room 2 誤差 `0.165 m`）與 Pure Pursuit（Room 3 誤差 `0.159 m`）端對端驗證。

### Prompt 2 — 記錄所有修改歷程
> 留下紀錄你做了什麼修改

- **執行與輸出成果**：整理從 ROS 1 / `test_pkg` 移植對照表、地圖障礙物規格、除錯歷程、驗證結果與新增檔案清單並留存為文件。

### Prompt 3 — 排查本機 `8080` 埠衝突來源
> 8080 埠衝突，我的8080在做什麼？

- **執行與輸出成果**：以 `ss`、`ps`、`systemctl status` 查明佔用 `0.0.0.0:8080` 的為系統開機服務 `/etc/systemd/system/webserver.service`（TurtleBot 4 / Create 3 的 `socat TCP-LISTEN:8080,fork,reuseaddr tcp:192.168.186.2:80` 轉發），因此保留系統服務不動、將本專案 Web HMI 維持於 `8088` 埠並內建自動遞補埠號機制。

### Prompt 4 — 單一 Launch 整併 DWB + Regulated Pure Pursuit 並加入網頁即時切換按鈕
> Regulated Pure Pursuit 演算法和+ DWB + Robot 2 + Web HMI + RViz2互相衝突嗎？能不能在網頁新增一個按鈕合成同一個launch

- **執行與輸出成果**：
  - 確認彼此不衝突；新增動態 Behavior Tree（`behavior_trees/end_of_term_nav_to_pose.xml`，使用 `ControllerSelector` 與 `PlannerSelector`）與整合參數檔 `param/end_of_term_waffle.yaml`，於同一 `end_of_term.launch.py` 同時載入 `DWB`、`PurePursuit` 與 `AStar`、`Dijkstra`。
  - 於 Web HMI 新增「導航演算法即時切換」按鈕，並於 `end_of_term_navigation.cpp` 補齊 `VOLATILE → TRANSIENT_LOCAL` QoS 中繼（`/end_of_term/select_controller` → `/controller_selector`）。
  - 單一輪 launch 實測通過：先以 `AStar + DWB` 抵達 Room 2（誤差 `0.176 m`），不重啟 launch 即時切換為 `Dijkstra + PurePursuit` 抵達 Room 3（誤差 `0.208 m`），Robot 2 全程正常跟隨。

### Prompt 5 — 合併並同步修正修改日誌與 README
> 你的修改日誌和readme沒改，把他們合併

- **執行與輸出成果**：將原分開的 `MODIFICATION_LOG.md` 與 `src/end_of_term/README.md` 合併為根目錄單一最新檔 `README.md`，刪除舊檔並同步修正章節編號、啟動指令、架構對照表與檔案清單。

### Prompt 6 — 對齊三視角地圖方向、修復鍵盤控制、新增第 3 台自主繞路雙向交會機器人
> 我希望網頁、rviz2、dazebo三者的地圖方向一致，然後我沒辦法用鍵盤控制，在新增一個一直在自主繞路的機器人，體現雙向交會功能

- **執行與輸出成果**：
  - **三視角方向一致**：修正 Gazebo 相機為 `<pose>0.0 -0.2 17.5 0 1.56 1.5708</pose>`、RViz2 `TopDownOrtho` `Angle: 0`，使 Web HMI、RViz2、Gazebo 統一為 `+X` 向右、`+Y` 向上（並於 RViz2 加入三機器人模型與雷達）。
  - **修復鍵盤控制**：於 Web HMI 加入瀏覽器 `WASD` / `↑↓←→` / `Space` 鍵盤控制（自動切入 `TELEOP`）；新增 `scripts/end_of_term_teleop.py` 並於桌面啟動 `end_of_term.launch.py` 時自動彈出專屬鍵盤終端機視窗；同步讓 `end_of_term_navigation.cpp` 支援方向鍵與自動切入 `TELEOP`。
  - **新增第 3 台雙向交會機器人（`robot_3`）**：建立翠綠色外觀模型 `models/end_of_term_patrol` 與 `src/end_of_term_patrol.cpp`，沿 19 航點於主走道、客廳與庭院持續自主繞路巡航，遇他車自動觸發 `PASSING_MEETING` 靠右交會避讓，並於 Web HMI 顯示綠色標記、黃色交會提示圈與巡航開關。
  - 三機器人實測全數通過（鍵盤 `/cmd_vel` 前進 `0.525 m`、Robot 3 與 Leader＋Follower 於主走道正面交會 `0.57~0.60 m` 觸發 `PASSING_MEETING` 禮讓避障並順利錯車通過）。

### Prompt 7 — 將所有使用者指令整合進 README
> 把我下給你的指令也整合進readme

- **執行與輸出成果**：於 `README.md` 新增本節「九、AI 協作 Prompt 與指令演進紀錄」，完整收錄歷次原始指令、需求確認與實測結果。

