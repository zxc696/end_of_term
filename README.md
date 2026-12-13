# `end_of_term` — ROS 2 Humble 智慧型機器人期末專案（說明與修改驗證紀錄）

- **日期**：2026-12-13
- **作業環境**：Ubuntu Linux / ROS 2 Humble / Gazebo Classic 11 / `TURTLEBOT3_MODEL=waffle` / Ollama (`gemma3:4b`、`llama3.2:3b` 即時切換)
- **工作空間**：`./`（專案根目錄，支援任意下載或 Clone 路徑）
- **套件路徑**：`./src/end_of_term/`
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
9. **本地語言模型 (`gemma3:4b` / `llama3.2:3b` 即時切換)、自建 AI 代理人與中文語音控制（簡報第 10 頁加分項目 01 & 03）**：
   - **本地推論引擎與免重啟熱切換**：直接對接本機 Ollama（自動探索 `/api/tags` 已安裝之 `gemma3:4b`、`llama3.2:3b` 等模型，亦相容 OpenAI-compatible 端點）；支援由 Web HMI、CLI 或 Topic **不斷線即時切換模型**（切換時自動卸載舊模型釋放記憶體、預熱新模型 KV-Cache，並**自動保留與接續完成切換前尚未完成的任務與佇列**），透過 GBNF JSON Schema 語法約束（`maxItems: 5` + `repeat_penalty: 1.15`）確保 100% 合法結構化輸出。
   - **純 Python 自建 Plan-and-Execute + 閉環重規劃代理人（`end_of_term_agent`）**：無外部重型框架依賴，持續整合 `/amcl_pose`、`/end_of_term/status`、`/scan`、Robot 2 與 Robot 3 即時感知；支援**多指令 FIFO 排隊依序執行**與**每筆指令完畢自動清除模型上下文**（防止長上下文拖慢 3B/4B 本地模型）、自然語言單/多房間導航、自訂房間序列、任意地圖座標 `(x, y)` 導航、演算法即時切換、多機器人協同、**感測閘控重規劃（Sensing-Gated Re-Planning）**、**導航失敗自動雙向切換演算法（`DWB ↔ PurePursuit`、`AStar ↔ Dijkstra`）閉環自癒重試**、**`<10ms` 緊急安全快速通道**（即刻煞停並清空佇列）與**人工接管自動中止護欄**。
   - **Web HMI 中文語音與即時推理視覺化**：支援麥克風裝置偵測（「🔄 偵測麥克風」）與即時收音音量條、Chrome 原生繁體中文語音辨識（`zh-TW`，可選自動送出與「🔊 語音回覆」TTS）及 `/api/stt` 離線備援介面，並於網頁即時展開「思考 → 工具呼叫 → 導航進度 → ROS 2 觀測 → 最終回覆」推理時間軸。
   - **啟動模式與防呆鎖定保護**：系統啟動預設為 **`TELEOP`（手動模式）**；一旦進入 **`AUTO` 自動導航模式**或由 **AI 代理人接管任務**（自動切換為 `AUTO`），Web HMI 方向鍵盤／`WASD`、獨立終端機與 C++ 導航節點皆同步**防呆鎖定手動控制**，避免誤觸干擾導航（唯獨 `Space` / `X` / `STOP` 急停永遠有效，按急停或手動切回 `TELEOP` 即解鎖）。
10. **空中四旋翼無人機（UAV）與專屬飛行操作介面（防穿牆、可穿窗、2.50 m 最高牆高限制）**：
   - **真實 ODE 物理飛控外掛（`libend_of_term_drone_plugin.so`）**：以 C++ Gazebo Classic 11 ModelPlugin 實作力控 PD 飛行與姿態自穩，採用平滑圓柱碰撞體（半徑 `0.21 m`、高 `0.14 m`，低摩擦防卡角），啟動即於客廳北側 `(-3.60, 3.80, 1.10)` 懸停升空（對準北客廳窗戶）。
   - **禁止穿牆 × 可穿越全屋 8 組窗戶 × 最高高度鎖定最高牆高（`2.50 m`）**：完整沿用 `turtlebot3_house` 實牆與 8 組真實窗戶開口（`z = 0.50 ~ 1.70 m`），搭配 Gazebo `ContactManager` 即時接觸法線投影（撞牆即止且可沿牆平滑滑動對準窗洞、禁止穿過牆壁／窗台／窗樑），並於 1000 Hz 物理迴圈強制將機頂高度限制於最高牆面 **`2.50 m`**（中心上限 `2.43 m`，無法翻越高牆），同時支援自動偵測與計數穿越 8 組窗戶進出室內／室外。
   - **專屬無人機操作介面（`http://localhost:8088/drone.html`）**：整合於同組 Web 伺服器（主控台頁首提供「🚁 無人機專屬控制介面」直達按鈕），包含含屋外空域與 8 組窗戶高亮標記的 2D 空域戰術地圖（支援點擊地圖飛往目標點）、`0 ~ 2.50 m` 即時高度剖面與窗戶高度對照尺、機載 FPV 第一人稱即時影像串流（`web_video_server` `:8089` → `/drone/camera/image_raw`）、地圖方向／機頭方向雙模式切換、雙虛擬遙控鍵盤與多鍵同時鍵盤飛控（`WASD` + `R/F` 或 `↑/↓` + `Q/E` 或 `←/→` + `Space` + `T/L`）、8 組窗戶穿越導引與事件日誌；另附獨立終端機飛控腳本 `end_of_term_drone_teleop.py`。

---

## 二、快速開始與常用啟動指令

### 前置步驟：安裝 Ollama 與下載本地語言模型（尚未安裝 Ollama 時）

本專案之自建 AI 代理人透過本機 **Ollama**（`http://127.0.0.1:11434`）執行本地語言模型。若電腦尚未安裝 Ollama，請先依序執行以下指令：

```bash
# 1. 安裝 curl（若尚未安裝）並安裝 Ollama（Ubuntu Linux 官方安裝腳本）
sudo apt update && sudo apt install -y curl
curl -fsSL https://ollama.com/install.sh | sh

# 2. 啟動並設為開機自動執行 Ollama 背景服務
sudo systemctl enable --now ollama
# （若系統未使用 systemd 或服務未自動啟動，可改另開終端機執行：ollama serve）

# 3. 下載本專案使用的本地語言模型（可依需求擇一或全部下載，支援網頁免重啟即時切換）
ollama pull gemma3:4b      # 預設模型（約 3.4 GB，中文理解與推理較佳）
ollama pull llama3.2:3b    # 輕量高速模型（約 2.0 GB，CPU 推論速度快）

# 4. 確認服務正常且模型皆已下載完成
ollama list
```

> **提示**：若未下載模型但想先測試 Gazebo 導航與多機器人功能，啟動時可加上 `enable_agent:=false` 跳過 AI 代理人節點。

### 編譯與載入環境

```bash
# 自動尋找並進入 end_of_term 專案工作空間根目錄（適用任意下載／Clone 路徑）
END_OF_TERM_WS="$(find "$HOME" -maxdepth 5 -type d -path '*/src/end_of_term' 2>/dev/null | head -n 1 | sed 's|/src/end_of_term$||')"
cd "$END_OF_TERM_WS"

source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select end_of_term
source install/setup.bash
export TURTLEBOT3_MODEL=waffle
```

### 1. 一鍵啟動完整期末系統（三機器人 + A*/Dijkstra + DWB/Pure Pursuit + 本地 LLM 自建代理人 + 中文語音 Web HMI + 鍵盤視窗 + RViz2）

```bash
ros2 launch end_of_term end_of_term.launch.py
```

啟動後：
- 建議以 **Google Chrome** 開啟 **`http://localhost:8088/`** 操作地面三台機器人與中文語音 AI 代理人，並可點擊右上角「**🚁 無人機專屬控制介面**」（或直接開啟 **`http://localhost:8088/drone.html`**）開啟獨立的無人機專屬飛控台（含 2D 屋外空域地圖、8 組窗戶導引、2.50 m 牆高剖面儀、FPV 即時影像與鍵盤／虛擬搖桿飛控）。
- 同時桌面會自動彈出 **`end_of_term Keyboard Teleop`** 終端機視窗，可直接於終端機按 `WASD` / 方向鍵或數字鍵 `1~9` 操控地面機器人。

常用啟動參數：
- `controller:=dwb` 或 `controller:=rpp`（設定啟動時預設控制器，啟動後仍可於網頁隨時切換）
- `enable_agent:=true|false`（預設 `true`，啟用本地 LLM 自建代理人）
- `llm_model:=gemma3:4b`（預設 `gemma3:4b`，可替換為其他 Ollama 模型）
- `llm_url:=http://127.0.0.1:11434`、`llm_provider:=ollama|openai_compat`
- `warmup_agent:=true|false`（預設 `true`，啟動時自動背景預熱模型與系統提示詞）
- `enable_robot_2:=true|false`（預設 `true`，跟隨機器人）
- `enable_robot_3:=true|false`（預設 `true`，自主繞路雙向交會機器人）
- `enable_drone:=true|false`（預設 `true`，空中四旋翼無人機，初始懸停於 `(-3.60, 3.80, 1.10)`）
- `open_teleop_terminal:=true|false`（預設 `true`，桌面模式下自動開鍵盤視窗）
- `enable_web:=true|false`（預設 `true`）
- `http_port:=8088`（預設 `8088`；若埠號被佔用會自動順延嘗試 `8088~8098`）
- `video_port:=8089`（預設 `8089`，供 `web_video_server` 串流無人機 FPV 鏡頭）
- `open_rviz:=true|false`（預設 `true`）
- `headless:=true|false`（預設 `false`）

### 2. 環境建圖模式（SLAM Toolbox，簡報第 4 頁）

```bash
# 終端機 1：啟動修改版 Gazebo 房屋 + SLAM Toolbox + RViz2
ros2 launch end_of_term end_of_term_slam.launch.py

# 終端機 2：以鍵盤遙控掃描建圖
ros2 run turtlebot3_teleop teleop_keyboard

# 終端機 3：建圖完成後存檔（於專案工作空間根目錄執行）
ros2 run nav2_map_server map_saver_cli -f "./src/end_of_term/map/end_of_term_house"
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

# 單獨啟動自建 AI 代理人節點（預設連本機 Ollama gemma3:4b）
ros2 launch end_of_term end_of_term_agent.launch.py llm_model:=gemma3:4b

# 開啟終端機 AI 代理人互動對話介面（CLI）
ros2 run end_of_term end_of_term_agent_cli.py

# 於獨立終端機啟用鍵盤模式操作房間導航節點（啟動主檔時可加 enable_navigation_node:=false）
ros2 run end_of_term end_of_term_navigation

# 單獨生成空中無人機（於 Gazebo 已啟動時）或開啟無人機終端機鍵盤飛控
ros2 launch end_of_term end_of_term_drone.launch.py
ros2 run end_of_term end_of_term_drone_teleop.py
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

# 自訂多房間巡檢序列與任意地圖座標導航（供 Agent 或指令直控）
ros2 topic pub --once /end_of_term/room_sequence std_msgs/msg/String "{data: '2,5,9'}"
ros2 topic pub --once /end_of_term/custom_goal geometry_msgs/msg/PoseStamped "{header: {frame_id: 'map'}, pose: {position: {x: 0.0, y: 0.5, z: 0.0}, orientation: {w: 1.0}}}"

# 向自建 AI 代理人下達自然語言任務、即時切換本地模型、中止任務與監看即時推理事件
ros2 topic pub --once /end_of_term/agent/select_model std_msgs/msg/String "{data: 'llama3.2:3b'}"
ros2 topic pub --once /end_of_term/agent/input std_msgs/msg/String "{data: '幫我去吃飯的地方，順便換成 Pure Pursuit'}"
ros2 topic pub --once /end_of_term/agent/cancel std_msgs/msg/Bool "{data: true}"
ros2 topic echo /end_of_term/agent/event
ros2 topic echo /end_of_term/agent/status

# 無人機專屬控制指令（起飛/降落/懸停/設高度/飛往座標）與遙測監看
ros2 topic pub --once /drone/command std_msgs/msg/String "{data: 'takeoff'}"
ros2 topic pub --once /drone/command std_msgs/msg/String "{data: 'set_alt:1.10'}"
ros2 topic pub --once /drone/command std_msgs/msg/String "{data: 'set_alt:2.50'}"
ros2 topic pub --once /drone/command std_msgs/msg/String "{data: 'goto:-3.80,6.45,1.10'}"
ros2 topic pub --once /drone/command std_msgs/msg/String "{data: 'land'}"
ros2 topic echo /drone/status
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
| （新增） | `end_of_term_agent/`（`__init__`、`rooms`、`llm_client`、`world_state`、`prompts`、`tools`、`agent_engine`） | 純 Python 自建 Plan-and-Execute + 閉環重規劃代理人核心，對接本機 Ollama `gemma3:4b` |
| （新增） | `scripts/end_of_term_agent_node.py`、`scripts/end_of_term_agent_cli.py`、`launch/end_of_term_agent.launch.py` | ROS 2 多執行緒代理人節點、終端機互動 CLI 與獨立啟動檔（同步整合至 `end_of_term.launch.py`） |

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

### 5. 本地語言模型（`gemma3:4b`）、自建 AI 代理人與中文語音 Web HMI
- **導航節點閉環擴充（`src/end_of_term_navigation.cpp`）**：
  - 於 `/end_of_term/status` JSON 補上單調遞增序號 `goal_seq` 與 `queued_rooms`，消除連續派發相同或相近房間時的狀態競態問題。
  - 新增 `/end_of_term/room_sequence`（自訂房間清單巡檢）與 `/end_of_term/custom_goal`（含地圖安全邊界保護之任意座標導航）。
- **純 Python 自建代理人套件（`src/end_of_term/end_of_term_agent/`）**：
  - **`llm_client.py`**：零外部依賴 `urllib.request` 用戶端，支援 Ollama `/api/chat`（GBNF JSON Schema 語法約束 + `keep_alive: 15m` + `repeat_penalty: 1.15` + 系統提示詞預熱）與 OpenAI-compatible `/v1/chat/completions`。
  - **`world_state.py` & `rooms.py`**：執行緒安全之即時世界狀態快照（AMCL/Odom、Nav2 狀態、LiDAR 三扇區淨空、Robot 2 與 Robot 3 位置與交會狀態）與 9 房間中英文語意別名＋區域距離計算。
  - **`tools.py` & `agent_engine.py`**：白名單工具註冊與參數驗證、**單指令無狀態自動清除上下文**（每筆指令結束即清空對話歷史，避免 3B/4B 模型上下文膨脹）、**FIFO 多指令佇列排程**（支援換行、分號 `;`/`；`、JSON `commands` 陣列或執行中連續送出／語音追加多筆指令依序執行）、**`<10ms` 緊急安全快速通道**（急停/取消繞過 LLM 即刻煞停並清空佇列）、**感測閘控重規劃**、**導航失敗自動切換 `PurePursuit → DWB` 閉環自癒**與人工接管搶佔中止護欄。
- **Web HMI 中文語音控制與防呆鎖定（`web/index.html`、`scripts/end_of_term_web_server.py`）**：
  - 新增「AI 自建代理人與中文語音控制」面板，支援「🔄 偵測麥克風」、Web Audio API 即時收音音量條、Chrome 原生繁體中文語音辨識（`zh-TW`，快捷鍵 `Alt+V`）、一鍵 Demo 指令按鈕、可展開之 `思考 → 工具呼叫 → 導航進度 → ROS 2 觀測 → 回覆` 時間軸，以及選配「🔊 語音回覆」（TTS）與 `/api/stt` 伺服器端離線轉文字擴充端點。
  - 系統預設以 `TELEOP` 手動模式啟動；點擊房間導航、切至 `AUTO` 或下達 AI 代理人任務時（代理人接管會自動切至 `AUTO`），自動禁用 Web 虛擬方向鍵盤並鎖定鍵盤 `WASD`/方向鍵與終端機手動移動（防呆保護），僅保留 `Space`/`X`/`STOP` 急停隨時可介入。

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
| 7 | 4B 本地模型 JSON 參數遺漏與多步驟遺忘 | 實測 `gemma3:4b` 於 14 欄位可選平坦 Schema 下會提早關閉 JSON 導致漏填 `enabled` 參數；單步 ReAct 於 3 步驟任務中段易遺忘切換控制器。 | 改為必填三欄位 **Plan-and-Execute + 閉環重規劃 Schema**（`{thought, plan:[{action, args}], reply}`），單輪即可一次規劃完整動作序列，同時保留每步 ROS 2 真實觀測與中斷重規劃能力。 |
| 8 | 4B 模型空間猜測與陣列重複填充截斷 | 查詢「最近庭院」時模型常於同輪猜測性附掛 `navigate_to_room(7)`；無上限 `plan` 陣列偶發重複填充多餘工具直到 `num_predict` 截斷。 | 加入**感測閘控重規劃**（執行 `find_nearest_room` 後中斷後續猜測步驟，回傳實際距離交由模型重規劃）並於 Schema 加 `maxItems: 5` 與 `repeat_penalty: 1.15`，5 項實測全數穩定通過。 |
| 9 | ROS 2 Python 腳本與套件同名遮蔽 | 原腳本 `scripts/end_of_term_agent.py` 與套件目錄 `end_of_term_agent/` 同名，導致 `ros2 launch` 啟動時發生 `ModuleNotFoundError: 'end_of_term_agent' is not a package`。 | 將執行腳本更名為 `scripts/end_of_term_agent_node.py`（維持 ROS 2 節點名稱 `end_of_term_agent`），重建後完整 E2E 啟動與推論一次通過。 |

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

4. **本地語言模型 (`gemma3:4b`) 與自建 AI 代理人情境驗證（5/5 全數通過）**：
   - **Case A（緊急安全快速通道）**：輸入「急停」→ **`0 ms`** 繞過 LLM 立即發送 `/mode='x'` 與零速 `/cmd_vel`。
   - **Case B（多工具語意理解＋多機協同）**：輸入「先暫停 Robot 2 跟隨，幫我去吃飯的地方，順便把區域控制器換成 Pure Pursuit」→ 準確排程執行 `set_robot2_follow(false)` → `set_navigation_algorithm(PurePursuit)` → `navigate_to_room(6)` 並抵達右下餐廳。
   - **Case C（空間推理與感測閘控重規劃）**：輸入「查詢目前三台機器人狀態，並帶我去離我最近的庭院」→ 透過 `find_nearest_room("courtyard")` 依 Leader 座標 `(-3.0, 1.0)` 測距改選較近的西南庭院（Room 8）並抵達。
   - **Case D（導航失敗閉環自癒重試）**：於 `PurePursuit` 模擬中央書房（Room 5）導航 `FAILED` → 代理人自動觀測失敗原因、切換區域控制器為 `DWB`、重試 Room 5 並成功抵達，同時於最終回覆回報途中與 Robot 3 雙向交會順利通過。
   - **Case E（自訂座標導航）**：輸入「導航到地圖座標 (0.0, 0.5)」→ 通過邊界安全檢查並呼叫 `navigate_to_pose(0.0, 0.5)` 抵達目標。

5. **全系統 ROS 2 + Gazebo + Nav2 + 三機 + Web HMI + `gemma3:4b` 端對端整合實測**：
   - 啟動 `ros2 launch end_of_term end_of_term.launch.py headless:=true open_rviz:=false open_teleop_terminal:=false`，25 秒內全系統就緒（`gemma3:4b` 自動完成預熱，Web HMI `http://127.0.0.1:8088/` 與 `/api/health` 均回傳 HTTP 200）。
   - 透過 `/end_of_term/agent/input` 模擬語音送出「幫我去左上臥室，順便把區域控制器切換成 Pure Pursuit」：`end_of_term_agent` 呼叫本機 `gemma3:4b` 規劃並驅動 Gazebo 中 Leader 自 `(-3.0, 1.0)` 實地導航（剩餘距離 `3.97m → 0.24m → 0.0m`）抵達 Room 2 左上臥室（`SUCCEEDED`），並即時切換區域控制器為 `PurePursuit`，最後回傳繁體中文完成報告。
   - 接續測試語音「急停」，`0 ms` 觸發安全快速通道，`/end_of_term/status` 立即切換為 `TELEOP` 停止機器人。

---

## 八、專案新增檔案完整清單（共 42 檔）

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
- `src/end_of_term/end_of_term_agent/__init__.py`
- `src/end_of_term/end_of_term_agent/rooms.py`
- `src/end_of_term/end_of_term_agent/llm_client.py`
- `src/end_of_term/end_of_term_agent/world_state.py`
- `src/end_of_term/end_of_term_agent/prompts.py`
- `src/end_of_term/end_of_term_agent/tools.py`
- `src/end_of_term/end_of_term_agent/agent_engine.py`
- `src/end_of_term/scripts/end_of_term_agent_node.py`
- `src/end_of_term/scripts/end_of_term_agent_cli.py`
- `src/end_of_term/scripts/end_of_term_teleop.py`
- `src/end_of_term/scripts/end_of_term_web_server.py`
- `src/end_of_term/web/index.html`
- `src/end_of_term/web/js/roslib.min.js`
- `src/end_of_term/launch/end_of_term.launch.py`
- `src/end_of_term/launch/end_of_term_agent.launch.py`
- `src/end_of_term/launch/end_of_term_house.launch.py`
- `src/end_of_term/launch/end_of_term_slam.launch.py`
- `src/end_of_term/launch/end_of_term_nav2.launch.py`
- `src/end_of_term/launch/end_of_term_web.launch.py`
- `src/end_of_term/launch/end_of_term_wall_follower.launch.py`
- `src/end_of_term/src/end_of_term_drone_plugin.cpp`
- `src/end_of_term/models/end_of_term_drone/model.config`
- `src/end_of_term/models/end_of_term_drone/model.sdf`
- `src/end_of_term/models/end_of_term_drone/drone.urdf`
- `src/end_of_term/web/drone.html`
- `src/end_of_term/scripts/end_of_term_drone_teleop.py`
- `src/end_of_term/launch/end_of_term_drone.launch.py`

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

### Prompt 8 — 新增本地語言模型 (`gemma3:4b`)、自建 AI 代理人與中文耳機語音 Web HMI（簡報第 10 頁加分項目）
> 我想要在這份專案新增本地語言模型及自建代理人，告訴我你的想法及實做

- **互動需求確認回覆**：
  > 我有下載gemma3:4b這個模型，用這個模型做。 Web HMI 可以加上中文語音輸入，用耳機的麥克風收音。你說的功能都可以加
- **執行與輸出成果**：
  - 擴充 `src/end_of_term_navigation.cpp`，於 `/end_of_term/status` 補出 `goal_seq` / `queued_rooms`，新增 `/end_of_term/room_sequence` 自訂房間序列巡檢與 `/end_of_term/custom_goal` 任意地圖座標導航（含安全邊界保護）。
  - 建立純 Python 零重型依賴自建代理人套件 `src/end_of_term/end_of_term_agent/`（`rooms.py`、`llm_client.py`、`world_state.py`、`prompts.py`、`tools.py`、`agent_engine.py`）與 ROS 2 節點 `scripts/end_of_term_agent_node.py`、CLI `scripts/end_of_term_agent_cli.py` 及 `launch/end_of_term_agent.launch.py`，整合進主啟動檔 `end_of_term.launch.py`。
  - 針對本機 Ollama `gemma3:4b` 實測調校為 **Plan-and-Execute + 閉環重規劃**（GBNF Schema `maxItems: 5` + `repeat_penalty: 1.15` + 感測閘控重規劃 + 失敗自動切 DWB 自癒 + `<10ms` 安全急停快道 + 人工接管自動中止）。
  - 升級 `web/index.html` 與 `scripts/end_of_term_web_server.py`，加入耳機麥克風偵測與即時收音音量條、Chrome 繁體中文語音輸入（`zh-TW`、`Alt+V`）、選配耳機語音回覆（TTS）、一鍵 Demo 指令與可展開推理追蹤時間軸。
  - 完成 5 項 `gemma3:4b` 代理人情境驗證及完整 ROS 2 + Gazebo + Nav2 + 三機 + Web HMI + `gemma3:4b` 端對端實機驗證全數通過。

### Prompt 9 — 微調 Web 語音介面文案、預設啟動手動模式並加入自動導航防呆鎖定與代理人接管切模式
> 偵測耳機那個按鈕的顯示改成偵測麥克風，語音回覆(耳機)的(耳機)移除，加入防呆設計，自動導航時，不能手動控制，代理人接管時，切換成導航模式，一開始啟動時設定成手動模式

- **執行與輸出成果**：
  - 更新 `web/index.html`：按鈕文案改為「`🔄 偵測麥克風`」、勾選項目改為「`🔊 語音回覆`」；網頁初始模式改為 `TELEOP 手動`；加入 `isManualControlAllowed()` 防呆鎖定，在 `AUTO` 自動導航或非 `TELEOP` 模式下自動停用方向鍵盤按鈕並阻擋 `WASD`/方向鍵發送 `/cmd_vel`（保留 `Space`/`X`/`■` 急停永遠有效）。
  - 更新 `src/end_of_term_navigation.cpp` 與 `scripts/end_of_term_teleop.py`：啟動預設模式改為 `TELEOP`（支援 `default_mode` 參數）；移除按 `WASD` 自動搶切 `TELEOP` 的舊邏輯，改為非 `TELEOP` 模式下鎖定手動移動並顯示防呆警告；離開 `TELEOP` 切入 `AUTO` 時立即煞停殘餘手動速度。
  - 更新 `end_of_term_agent/agent_engine.py` 與 `world_state.py`：代理人接管非急停任務時立即發送 `/mode = 'o'` 切換至 `AUTO` 導航模式並廣播接管提示，同步觸發全介面手動控制防呆鎖定。
  - 重新編譯並完成 ROS 2 實機 4 項驗證全數通過（啟動模式 `TELEOP` → Web 標籤與預設狀態正確 → 代理人接管即時切為 `AUTO` → 急停即時切回 `TELEOP`）。

### Prompt 10 — 新增 `llama3.2:3b` 並支援本機多模型即時熱切換
> 我新增了llama3.2:3b這個模型，讓我可以即時選擇用哪個模型

- **執行與輸出成果**：
  - 於 `end_of_term_agent/llm_client.py` 新增 `set_model()` 與 `unload()`（對 Ollama 發送 `keep_alive: 0` 即時釋放舊模型記憶體，避免 14 GiB 主機同時常駐多模型造成記憶體吃緊）。
  - 於 `scripts/end_of_term_agent_node.py` 新增 `/end_of_term/agent/select_model` 訂閱與 `available_models` 動態探索回報（自動列舉 Ollama `/api/tags` 所有已下載模型），支援免重啟即時切換模型並背景預熱。
  - 於 `web/index.html` 新增「**🧠 模型即時切換**」一鍵模型膠囊列與「**🔄 更新模型**」按鈕（對話氣泡同步標註執行模型名稱，方便 Demo 比較 `gemma3:4b` 與 `llama3.2:3b`）；於 `scripts/end_of_term_agent_cli.py` 新增 `/models` 與 `/model <名稱/編號>` 指令。
  - 完成實機 ROS 2 雙向熱切換驗證：`gemma3:4b → llama3.2:3b`（預熱 0.7s，單輪推理 3.9s，完整任務 8.65s 成功切換 `PurePursuit`）→ 切回 `gemma3:4b` 全數通過。

### Prompt 11 — 單指令執行完畢自動清除上下文，並支援多指令 FIFO 佇列依序執行
> 代理人在執行完指令後要清除上一個指令，避免模型讀取過長上下文，我想設計成可以一次給多個指令，照順序執行

- **執行與輸出成果**：
  - 更新 `end_of_term_agent/agent_engine.py`：預設改為單指令無狀態模式（`retain_memory=False`），每筆指令完成立即清除訊息與歷史上下文（回報 `context_cleared: true`），並新增 `split_multi_commands()` 支援換行、分號（`;`／`；`）、`||` 與條列編號自動切分多筆指令。
  - 更新 `scripts/end_of_term_agent_node.py`：導入專屬 FIFO 任務消費執行緒（`_queue_worker_loop`），可一次送入多筆指令（或於執行中連續輸入／語音追加）依序排隊執行，且每兩筆指令之間自動清除上一筆模型上下文；急停（`<10ms`）與人工接管／中止會同步清空待執行佇列確保安全；支援單筆移除（`remove_queue_item`）與清空佇列（`clear_queue`）。
  - 更新 `web/index.html` 與 `scripts/end_of_term_agent_cli.py`：網頁改為多行輸入框並新增「**📋 指令佇列 (FIFO)**」即時監控面板（顯示執行中與排隊清單、單筆刪除 `✕`、`🧹 清空佇列`、`⏹ 全部中止` 與一鍵「3 指令依序排隊」Demo 鈕）；CLI 新增 `/queue` 與 `/clear`（清空佇列）。
  - 完成實機 ROS 2 + `llama3.2:3b` 佇列驗證：一次送出 3 筆指令「`暫停 Robot 2 跟隨；將區域控制器換成 Pure Pursuit；恢復 Robot 2 跟隨`」，嚴格依序執行完成（`r2=[False, True]`、`controller=PurePursuit`），三筆之 `prompt_tokens` 維持平穩 `[1100, 1101, 1099]`（零上下文膨脹、`memory_turns=0`）；再測試排隊中送「急停」，`0 ms` 急停並清空佇列。

### Prompt 12 — 新增「導航失敗自動嘗試切換演算法」雙向自癒規則
> 新增規則。若導航失敗，可以嘗試切換演算法

- **執行與輸出成果**：
  - 更新 `end_of_term_agent/prompts.py`、`tools.py` 與 `agent_engine.py`：將導航失敗自癒規則全面雙向化，涵蓋單房間（`navigate_to_room`）、多房間序列（`navigate_room_sequence`）與自訂座標（`navigate_to_pose`）；無論起初使用何種演算法，只要回傳 `FAILED` 或 `TIMEOUT`，皆會自動附加 `suggested_algorithm` 與追蹤已嘗試過的 `(planner, controller)` 組合，依序嘗試尚未測試過的 `DWB ↔ PurePursuit` 與 `AStar ↔ Dijkstra` 組合（最多重試 2 次，防止無窮迴圈）。
  - 實機驗證：`AStar + DWB` 導航中央書房失敗後，`llama3.2:3b` 自動切換為 `Dijkstra + PurePursuit` 並重試成功抵達。

### Prompt 13 — 全面提升三台機器人與手動／自動導航速度
> 機器人移動速度增加

- **執行與輸出成果**：
  - **Leader（Nav2）**：同步調高 `param/end_of_term_waffle.yaml`（及 `*_dwb.yaml`、`*_rpp.yaml`）之 `DWB`（`0.26 → 0.48 m/s`、`1.2 → 1.8 rad/s`）、`PurePursuit`（`0.24 → 0.45 m/s`、`1.0 → 1.6 rad/s`、動態前視距 `0.85 → 1.05 m`）與 `velocity_smoother` 上限（`[0.48, 0.0, 1.8]`）。
  - **Robot 2（Follower）與 Robot 3（Patrol）**：於 `launch/end_of_term.launch.py`、`src/end_of_term_follower.cpp`、`src/end_of_term_patrol.cpp` 及 SDF 輪組加速度同步提速（Robot 2 `0.22 → 0.44 m/s`、Robot 3 `0.20 → 0.36 m/s`、輪加速度 `1.0 → 2.0`）。
  - **手動控制與沿牆避障**：同步提升 `web/index.html`（`0.22 → 0.42 m/s`、轉向 `0.85 → 1.35 rad/s`）、`scripts/end_of_term_teleop.py` 與 `src/end_of_term_navigation.cpp`（上限 `0.26 → 0.48 m/s`）及 `src/end_of_term_wall_follower.cpp`（`0.20 → 0.34 m/s`）。
  - 重新編譯並完成 Gazebo + Nav2 實機測速：Leader 峰值 **`0.48 m/s`**、Robot 2 峰值 **`0.42 m/s`**、Robot 3 峰值 **`0.36 m/s`**，平順通過門洞抵達 Room 2（`SUCCEEDED`）。

### Prompt 14 — 切換模型後自動保留並接續完成未完成任務
> 切換模型後未完成的任務要繼續完成

- **執行與輸出成果**：
  - 更新 `scripts/end_of_term_agent_node.py` 與 `end_of_term_agent/agent_engine.py`：任務執行中途切換模型時，不再丟棄進行中的任務，而是標記暫停、保留已成功步驟摘要（`resume_note`）並將未完成任務放回 FIFO 佇列首位（`appendleft`），待新模型載入預熱完成後自動喚醒佇列，由新模型無縫接續完成該筆與後續所有排隊任務（若使用者明確按急停或手動中止則仍立即清空不續跑）。
  - 實機 ROS 2 驗證：送出 2 筆任務並於第 1 筆執行中途由 `gemma3:4b` 切換至 `llama3.2:3b`，系統自動暫停並保留第 1 筆於佇列首位，切換完成後由 `llama3.2:3b` 依序完成全部 2 筆任務（`r2=[False, True]`、`completed=2`、`queue_len=0`）。

### Prompt 15 — 於 README 補充 Ollama 安裝與本地模型下載教學
> 在readme中要加入下載本地模型的指令，預設使用者沒有ollama

- **執行與輸出成果**：於 `README.md` 第二節最前方新增「前置步驟：安裝 Ollama 與下載本地語言模型（尚未安裝 Ollama 時）」，完整補齊 `curl` 與 Ollama 官方安裝指令、`systemctl enable --now ollama`（及 `ollama serve` 備援）、下載 `gemma3:4b` 與 `llama3.2:3b` 的 `ollama pull` 指令、`ollama list` 驗證步驟與 `enable_agent:=false` 說明。

### Prompt 16 — 將 README 固定工作空間路徑改為自動尋找 `end_of_term` 專案位置
> cd "/home/es912/Downloads/End of Term" 這一段改成尋找end_of_term專案位置

- **執行與輸出成果**：將 `README.md` 編譯與載入環境中的寫死路徑改為自動搜尋 `*/src/end_of_term` 並切入專案根目錄的通用指令（相容含空白字元的路徑與任意使用者電腦），同步將 `map_saver_cli` 存檔路徑改為相對路徑 `./src/end_of_term/map/end_of_term_house`。

### Prompt 17 — 全專案相對路徑與可攜性盤點
> 確保都採用相對路徑

- **執行與輸出成果**：全面掃描 `src/end_of_term/`（C++、Python、Launch、YAML、地圖、World、SDF、RViz、Web HMI、CMakeLists）、`.vscode/` 與 `README.md`，確認所有程式碼與資源皆使用相對路徑或 ROS 2 `get_package_share_directory('end_of_term')` 動態定位（無任何 `/home/...` 寫死路徑），並將 `README.md` 頂部工作空間欄位改為 `./`（專案根目錄）。

### Prompt 18 — 新增空中四旋翼無人機（防穿牆、可穿越窗戶、2.50 m 最高牆高限制）與專屬控制介面
> 新增一台無人機在天上飛，不能穿牆，但可以穿越窗戶，最高的飛行高度限制在最高的牆一樣高。多做一個專門控制這台無人機的操作界面。

- **執行與輸出成果**：
  - **C++ Gazebo ODE 物理飛控外掛（`src/end_of_term_drone_plugin.cpp` → `libend_of_term_drone_plugin.so`）**：於 Gazebo 1000 Hz 物理更新迴圈實作力控 PD 速度追蹤與機體座標系姿態自穩（`RelativeAngularVel` + `AddRelativeTorque`），搭配 Gazebo `ContactManager` 即時偵測牆面接觸並投影消去向內推力（禁止穿牆且可沿牆平滑滑動對準窗洞）；硬限制機頂飛行高度 `top_z ≤ 2.50 m`（中心 `z ≤ 2.43 m`，與 `turtlebot3_house` 最高牆面 `2.50 m` 完全齊平且無法翻越）；內建 8 組實牆窗戶開口穿越偵測、30 Hz `/drone/odom` + TF（`map → drone/base_link`）與 10 Hz `/drone/status` JSON 遙測。
  - **四旋翼無人機模型（`models/end_of_term_drone/model.{sdf,config}`、`drone.urdf`）**：採平滑圓柱碰撞體（`r=0.21 m, h=0.14 m`，低摩擦防卡滯，輕鬆通過所有 `1.15~2.55 m` 寬 × `1.20 m` 高窗戶與 `0.90 m` 門洞）、4 組旋轉螺旋槳、紫紅機罩＋前青後紅航向燈與機載 FPV 前向鏡頭（`/drone/camera/image_raw`），同步整合至 `end_of_term_drone.launch.py`、`end_of_term.launch.py`、`end_of_term_web.launch.py`（`web_video_server` `:8089`）與 `rviz/end_of_term_nav.rviz`。
  - **專屬無人機操作介面（`web/drone.html` + `scripts/end_of_term_drone_teleop.py`）**：於 `http://localhost:8088/drone.html` 提供獨立無人機飛控台（並於主控台 `index.html` 頁首加入快速入口按鈕與地圖無人機標記），含 2D 含屋外空域與 8 組窗戶戰術地圖、`0~2.50 m` 牆高天花板剖面與窗戶開口對照尺、即時 FPV 影像串流與 HUD 準星、地圖／機頭雙座標系切換、雙虛擬搖桿與多鍵鍵盤飛控、8 組窗戶一鍵對準／穿越導引及飛行事件日誌。
  - **實機 Gazebo + ROS 2 + Web 端對端驗證（12/12 全數通過）**：
    - 出生懸停 `(-3.60, 3.80, 1.10)` 零漂移；全力爬升強制鎖定於 `top_z = 2.500 m`（`z = 2.429 m, ceiling_limited=true`）。
    - 於 `2.50 m` 上限衝撞北牆窗樑遭 `Wall_83` 阻擋（`y = 4.99 m`，無法翻牆）；於 `1.10 m` 衝撞實牆遭 `Wall_101` 阻擋（`x = -0.33 m`，無法穿牆）；於 `0.30 m` 衝撞窗台遭 `Wall_83` 阻擋（`y = 4.99 m`）。
    - 於 `1.10 m` 窗戶高度帶順利穿越北客廳左窗 `N1` 飛至屋外 `y = 7.55 m`（`zone=OUTDOOR, cross_count=1`），再由同窗飛返屋內 `y = 4.19 m`（`zone=INDOOR, cross_count=2`）。
    - 平穩降落（`z = 0.069 m, LANDED`）、一鍵起飛（`z = 1.099 m`）、`/drone.html` 與 `/index.html`（HTTP 200）及 `:8089` `/drone/camera/image_raw` 即時 JPEG 畫面全數驗證通過。

