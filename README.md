# swarm_demo — NCTU-NCRL 三機編隊 Demo

Day1 環境建置：Docker image + `ncrl_formation`（catkin package: `flight_control`）
編譯打通。範圍與依據見 `formation_demo_spec.md`（附件，未收錄進本 repo）。

## 目錄結構

```
.
├── Dockerfile                     # osrf/ros:noetic-desktop-full + mavros/vrpn/osqp/osqp-eigen
├── scripts/
│   ├── build_image.sh             # docker build -t swarm_demo:noetic .
│   └── run_container.sh           # docker run（--network host, --privileged, device passthrough 可選）
└── catkin_ws/src/ncrl_formation/  # vendored from https://github.com/NCTU-NCRL/ncrl_formation
```

`ncrl_formation` 是 vendor 進來的（clone 後移除 `.git`），方便之後 4.1/4.2/4.3
的修改直接被本 repo 的 git 歷史追蹤，不用處理 submodule。

## 使用方式

```bash
bash scripts/build_image.sh     # build image
bash scripts/run_container.sh   # 進容器（--network host + --privileged）
```

容器內 `.bashrc` 已自動 source `/opt/ros/noetic/setup.bash` 與
`~/catkin_ws/devel/setup.bash`。

## Day2：真實硬體接線

`formation_cbf.launch` 現在會啟動 VRPN client（`vrpn_server` launch arg，預
設值是 placeholder，需要在現場改成 Motive PC 實際 IP；port 固定 3883，這是
`vrpn_client_ros/sample.launch` 內部寫死的，這裡沒開放覆寫），並支援
`mav1_fcu_url`/`mav2_fcu_url`/`mav1_gcs_url`/`mav2_gcs_url` 四個 arg 覆寫兩台
follower 各自的飛控連線（預設仍是 SITL loopback，方便沒有硬體時的 bench 測
試不受影響）。現場啟動時用：

```bash
roslaunch flight_control formation_cbf.launch \
  vrpn_server:=<Motive PC IP> \
  mav1_fcu_url:=/dev/mav1_telem:57600 \
  mav2_fcu_url:=/dev/mav2_telem:57600
```

`/dev/mav1_telem`、`/dev/mav2_telem` 是固定 symlink，避免兩顆 telemetry 模組
的 `/dev/ttyUSB0`/`/dev/ttyUSB1` 因插拔順序或重開機而互換。安裝方式：

1. 現場把兩顆 telemetry 模組個別插上，用 `udevadm info -a -n /dev/ttyUSB0 |
   grep '{serial}' | head -n1` 查出各自的序號，填入
   `scripts/udev/99-swarm-telemetry.rules` 取代 placeholder。
2. `sudo cp scripts/udev/99-swarm-telemetry.rules /etc/udev/rules.d/ &&
   sudo udevadm control --reload-rules && sudo udevadm trigger`
3. 確認 `/dev/mav1_telem`、`/dev/mav2_telem` 出現在 host 上，再跑
   `scripts/run_container.sh`（已改成 `--device=/dev/mav1_telem
   --device=/dev/mav2_telem` 直接 passthrough 這兩個固定路徑）。
4. **Motive 端 VRPN streaming port 必須設定為 3883**——這支 repo 目前裝的
   `vrpn_client_ros` 版本沒有開放 port 參數覆寫（寫死收 3883，見
   `formation_cbf.launch` 開頭註解），Windows 防火牆也要放行這個 UDP port。
   如果 Motive 設定成別的 port，現場會連不上、但不會有明顯錯誤訊息（只會
   卡在 `pose_init` 一直等），排查時容易搞混方向，先確認這一項。

`leader_pose` 節點（發布 `/uav_start`、`/uav_kill`、`/uav_resume`，鍵盤
`s`/`k`/`g`）目前**不在任何 launch 檔內**（它用 `getch()` 讀鍵盤，需要獨佔
TTY，塞進 `roslaunch` 會讀不到按鍵），改用 `start_demo_tmux.sh` 在獨立 pane
用 `rosrun` 啟動。這支腳本要在 container 內執行（build image 時已複製到
`~/catkin_ws/start_demo_tmux.sh`）：

```bash
bash scripts/run_container.sh          # 進 container
./start_demo_tmux.sh \                  # 在 container 內執行
  vrpn_server:=<Motive PC IP> \
  mav1_fcu_url:=/dev/mav1_telem:57600 mav2_fcu_url:=/dev/mav2_telem:57600
```

不帶參數執行則沿用 launch 檔預設值（SITL loopback fcu_url + placeholder VRPN
server），適合沒有硬體時檢查節點是否都正常啟動。

`start_demo_tmux.sh` 開起來的 pane：pane 0 是 `roslaunch`、pane 1 是
`leader_pose` 鍵盤面板、**pane 2 是隊形切換選單**（`formation_menu.sh`，spec
4.3）——列出幾組預設偏移量（V 字/並排/縱列）可以直接選，也可以選「自訂偏移
量」手動輸入 `dx1 dy1 dx2 dy2`。背後是發布 `/formation_cmd`，`formation_node`
會在 4 秒內線性內插過去，不是瞬間跳。`MONITOR_PANE=1 ./start_demo_tmux.sh`
會多開第 4 個 pane 監看兩台的 `mavros/state`。

### 鍵盤面板：這個真機架構下哪些鍵有效

`leader_pose` 印出的選單有 9 個鍵，但這次 demo（leader 用遙控器飛、地面站
只算 followers 的編隊指令）**只有 4 個鍵是真的有作用**：

| 鍵 | 作用 | 這個架構下是否有效 |
|---|---|---|
| `s` | 發布 `/uav_start`，讓兩台 follower 通過 arm/OFFBOARD 的等待閘 | ✅ 有效 |
| `k` | 發布 `/uav_kill`，觸發兩台 follower 進入 `AUTO.LOITER` hold | ✅ 有效 |
| `g` | 發布 `/uav_resume`，兩台都連續健康滿 1.5 秒才會真的解除 hold；如果是在 `l` 觸發降落後按 `g`，效果是**中止降落、重新回到 OFFBOARD 編隊追蹤**（等於 go-around） | ✅ 有效 |
| `l` | 發布 `/uav_land`，廣播讓兩台 follower 切到 PX4 原生 `AUTO.LAND`（自動下降+觸地偵測+飛控端解鎖） | ✅ 有效，**但有重要限制，見下方單獨一節** |
| `t`/`e`/`w`/`r`/`p` | 控制 `leader_pose_node` 內建的**虛擬 leader**（起飛/軌跡/航點/追蹤/停止），發布到 `/leader_pose` | ❌ **完全無效** —— 這次真機 leader 的位置是遙控器飛、Motive 直接讀 `/vrpn_client_node/LEADER/pose`，`formation_node` 也是直接讀這個 topic，沒有任何節點訂閱 `/leader_pose`。按這些鍵只會讓終端機印出對應的 log（例如「leader start takeoff」），**不會對真機或編隊邏輯產生任何影響** |

**現場操作注意**：情急之下按到 `t`/`e`/`w`/`r`/`p` 不會讓系統「卡住」或
「壞掉」——因為它們本來就沒被任何東西消費，是安全的無效按鍵，但也**不會
產生任何預期的效果**，不要誤以為按了就會發生什麼。`l` 現在不在這個無效清單
裡了，它是真的會讓兩台 follower 開始自動降落，按之前要先確認下方限制。

### `l` 觸發降落的限制：離開 OFFBOARD 後 CBF 避碰失效

`l` 一按下去，兩台 follower 會呼叫 `mavros/set_mode` 切到 PX4 原生
`AUTO.LAND`（`include/flight_control/failsafe.h` 的 `call_auto_land()`）
──**這個瞬間兩台就離開 OFFBOARD，這個 repo 的 CBF 避碰邏輯不再對它們有
任何作用，下降過程完全交給 PX4 各自獨立處理，兩台之間不會互相避讓**。

**觸發前務必確認**：兩台目前的隊形間距夠大（例如切回預設 V 字，不要在縱列
或間距小的隊形下觸發），且 leader 也已經降到安全高度附近，不會干擾降落中
的 followers。`AUTO.LAND` 的自動觸地判斷準不準，也依賴 `checklist.md` B2
項（PX4 外部視覺融合參數）有沒有正確設定飛控端的高度來源，那個目前還是
TODO，代表 `AUTO.LAND` 觸地偵測這件事**這次全鏈路重測完全沒驗證過**，第一
次用建議在低空／有安全網的環境先測。

按 `g` 可以在降落過程中中止、拉回 OFFBOARD 編隊追蹤（沿用既有的 resume 機
制），跟 `k`/`g` 一樣是廣播＋one-shot pulse 設計，可以重複觸發。

### `k` 的觸發範圍：廣播給兩台，不是選擇性的

按下 `k` 會**同時**讓 MAV1 跟 MAV2 兩台 follower 進入 `AUTO.LOITER` hold，
沒有辦法只 kill 其中一台——`leader_pose_node` 是用**全域絕對 topic**
`/uav_kill` 發布（不分 namespace），MAV1、MAV2 的 `velocity_cbf_generator`
也是訂閱同一個絕對 topic，所以這是廣播設計，不是巧合。按下 `k` 之後預期
兩台會**同時**收到並各自獨立記一筆 log（`fail-safe: AUTO.LOITER requested
(manual /uav_kill)`），`g` 恢復時也是兩台各自獨立判斷是否已經連續健康滿
1.5 秒——如果只有一台健康、另一台還沒，log 會清楚印出是哪一台的
`self_ok`/`neighbor_ok`/`leader_ok` 還沒過。

## Day1 Go/No-Go 檢查清單

已在本次開發環境完成、可離線驗證的項目：

- [x] Docker image build 成功（`osrf/ros:noetic-desktop-full` + mavros/mavros-extras
      + vrpn-client-ros + tf + build-essential/cmake/git，osqp v0.6.3 與
      osqp-eigen 皆從原始碼編譯安裝）
- [x] mavros geographiclib datasets 已安裝（避免 mavros 啟動報錯）
- [x] `catkin_make` 編譯 `ncrl_formation`（package `flight_control`）**0 error**
- [x] 目標執行檔存在：`devel/lib/flight_control/{formation, velocity_cbf_generator, keyboard_panel}`
- [x] `roscore` 可在 `--network host` 容器內正常啟動
- [x] `velocity_cbf_generator`、`keyboard_panel` 兩個節點 `rosrun` 後能正常啟動、
      持續運行不 crash（無 mocap/飛控資料下卡在等待輸入，屬預期行為，log 顯示
      `Wait for pose and desired input init 0,0`）
- [x] `vrpn_client_ros` 的 `vrpn_client_node` 能正常啟動並持續運行（未接 Motive PC，
      沒有連線資料屬預期）
- [x] `formation` 節點會在啟動時因缺少 ROS param `laplacian` 而 assert 結束
      （`ROS_ASSERT(laplacian_param.getType() == XmlRpc::XmlRpcValue::TypeArray)`，
      `formation_node.cpp:109`）。這不是編譯或 Docker 環境的問題，而是這個
      repo 目前沒有任何 launch 檔案設定 `laplacian` 這個 rosparam —
      屬於 spec 4.1（Laplacian 拓樸從 5x5 改 3x3、星狀編隊）要補上的設定，
      **本次 Day1 範圍不處理**。

需要現場設備才能勾選、本次無法驗證的項目（依 spec 5. Day1 段落）：

- [ ] 確認現場 Ubuntu 版本、Motive 版本（本 repo 已預設走 Noetic，因為全跑在
      Docker 內，主機版本不影響 base image 選擇，但仍建議現場跑
      `lsb_release -a` 確認 Docker 本身能正常運作）
- [ ] Motive 校正相機、定義 3 個 rigid body（leader, MAV1, MAV2）、開 VRPN
      streaming、Up Axis 設 Z-up
- [ ] Ubuntu 筆電與 Motive PC 網路互通（`ping <MotivePC_IP>`）
- [ ] Windows 防火牆開放 UDP 3883
- [ ] `vrpn_client_ros` 實際收到三個 rigid body 的 pose，且移動方向與實際一致
- [ ] telemetry 裝置路徑確認與 udev 固定命名（`/dev/ttyUSB0`, `/dev/ttyUSB1`）

## Day3：分散式機載電腦部署

老師要求把架構從「地面站單一電腦跑所有節點」改成「每台 follower 用自己的
機載電腦跑完整 formation+CBF pipeline，地面站只提供 mocap 位置資訊」。**這
是部署拓樸的改變，不是控制邏輯的改變**：`formation_node.cpp`、
`velocity_cbf_generator_node.cpp`、`topic_tool.cpp`、`failsafe.h` 完全沒有
修改，ROS topic 通訊網路透明，程式不會意識到訂閱的 topic 來自本機還是網路
另一端。

### 架構對照

改動前：地面站單一電腦跑 `roscore` + `vrpn_client_ros` + 兩台 MAV 的
`mavros`/`formation`/`velocity_cbf_generator`，透過跨機身 telemetry radio
連兩台飛控（`formation_cbf.launch`，仍保留作為 SITL/無硬體開發替代方案，
見該檔案頭部註解）。

改動後：
- **地面站**：`roscore` + `vrpn_client_ros` + `leader_pose` 鍵盤面板
  （`ground_station.launch` + `rosrun flight_control leader_pose`，透過
  `start_demo_tmux.sh` 一次啟動）。不再需要 mavros/osqp，因為不直接連任何
  FCU。
- **每台機載電腦**（Jetson 類 ARM64，原生安裝、不走 Docker，見
  `scripts/setup_onboard_native.sh`）：`mavros` + `topic_tool` + `formation`
  + `velocity_cbf_generator`（`mav_onboard.launch`，用 `uav_id`/`mav_name`
  帶不同值分別跑 MAV1/MAV2，透過 `start_mav_tmux.sh` 啟動），透過 WiFi 連
  地面站的 ROS Master 與 mocap pose topic，透過**有線直連**自己機身上的
  FCU。

### 三台機器的 ROS 網路設定

地面站作為 ROS Master：`ROS_MASTER_URI=http://<地面站IP>:11311`。每台機載
電腦設定 `ROS_MASTER_URI` 指向地面站、`ROS_IP` 設成自己的網卡位址（由
`scripts/setup_onboard_native.sh` 寫入 `~/.bashrc`，現場實際 IP 需自行改
placeholder）。三台機器須在同一個 WiFi 網段。

**⚠️ 新風險**：原本架構刻意讓 mocap 資料走有線網路，避免 WiFi 延遲影響即
時控制。這次改動後，LEADER/MAV1/MAV2 的 pose topic 必須透過 WiFi 從地面站
傳到機載電腦，變成即時控制迴路的一部分，不再只是監控用途——這是舊架構沒有
的新風險來源，優先度與硬體接線同級，見 `checklist.md` A5。

### 待現場確認事項

機載電腦型號/FCU 連接方式/OS 環境/現場 WiFi 狀況等尚未實際確認的項目，列於
repo 根目錄 `check_consensus.md`，實作前逐項核對。

### Leader 飛行模式

Leader 全程使用 PX4 `POSITION`（`POSCTL`）模式，不是 `AUTO.LOITER`——後者
是全自動模式、不接受搖桿手動輸入，是設計給 follower 自動 fail-safe 用的
（見 `include/flight_control/failsafe.h`）。這是操作/checklist 層面的修正，
不需要改程式碼，見 `checklist.md` B4。

### 起飛流程與連通性檢查

沿用既有 4.4 設計（見上方鍵盤面板/`k`/`g` 說明），差異在於步驟 2 的連通性
檢查：現在要分別 SSH 進兩台機載電腦看 `rostopic echo`/log（不是像之前在同
一台地面電腦上看兩個 namespace）。建議 SSH 而非逐機開 QGC——QGC-per-follower
需要每台機載電腦的 `gcs_url` 額外轉發 MAVLink，等於在 ROS-over-WiFi 之外再
疊加一條新的網路路徑，起飛前風險沒必要疊加；SSH + `rostopic echo`/`hz`
直接檢查真正閘控 arming 的 topic（`mavros/state`），驗證的是控制迴路實際
依賴的訊號路徑本身，QGC 可保留作為老師的視覺化備援，但不作為主要檢查閘門。

## 無硬體動態驗證

`test/formation_cbf_no_fcu.launch` 檔頭註解一直提到「見 README "無硬體動態
驗證"」，但這個章節之前從未真的寫過——這裡補上，同時記錄分散式拓樸新增的
對應版本。

兩條路徑共用同一套假硬體腳本（`catkin_ws/src/ncrl_formation/scripts/`），
差別只在於單機版把 MAV1/MAV2 兩台包在同一個 launch 檔，分散式版把它們拆成
獨立檔案（跟正式部署的 `ground_station.launch`/`mav_onboard.launch` 拆法
一致）：

| 驗證什麼 | 單機版（既有） | 分散式版（新增，對應真實部署拓樸） |
|---|---|---|
| 假 mocap pose | `scripts/test_fake_pose_pub.py`（手動起，一個 topic 一個 instance） | `launch/test/ground_station_test.launch`（同一支腳本，包成 launch 檔，發布到跟真 `ground_station.launch` 完全相同的 topic 名稱） |
| 假飛控 | `scripts/test_fake_mavros_state_pub.py` + `test_fake_mavros_services.py`（各自獨立、無狀態，只能從 log 看有沒有呼叫 `set_mode`） | `scripts/test_fake_mavros.py`（單一 stateful process，`set_mode`/`arming` 呼叫會真的反映到 `mavros/state`，可以直接 `rostopic echo` 斷言模式轉換） |
| 控制邏輯 | `launch/test/formation_cbf_no_fcu.launch`（MAV1+MAV2 同一檔） | `launch/test/mav_onboard_test.launch`（`uav_id`/`mav_name` 參數化，一次一台，跟 `mav_onboard.launch` 介面一致） |
| 假 `/uav_start`等 | 手動 `rosrun flight_control leader_pose`（互動鍵盤） | 同左，或 `scripts/test_fake_uav_control_pub.py start\|kill\|resume\|land`（非互動，可寫進腳本重複執行） |

### 分散式版怎麼跑

不需要 Jetson、不需要真 FCU、不需要 Motive——任何 2-3 台一般電腦（或甚至
同一台開多個終端機，但那樣測不到跨機網路廣播）即可：

```bash
# 「地面站」角色機器（此路徑無真 VRPN，不需要帶 vrpn_server）
bash scripts/run_software_test_ground.sh

# 「MAV1」角色機器（另一台，或同機另一終端機）
bash scripts/run_software_test_mav.sh uav_id:=1 mav_name:=MAV1

# 「MAV2」角色機器
bash scripts/run_software_test_mav.sh uav_id:=2 mav_name:=MAV2
```

三台機器需先設好共用的 `ROS_MASTER_URI`/各自的 `ROS_IP`（跟正式部署一致，
見上方「Day3：分散式機載電腦部署」章節），這件事本身現在就能測（不用等
Jetson 到貨）。跑起來之後可以驗證：分散式 launch 檔本身能否獨立啟動、
`/uav_start`/`/uav_kill`/`/uav_resume`/`/uav_land` 跨機廣播、staleness
watchdog 時序（0.5 秒閾值）、CBF gating、統一 fail-safe/resume（1.5 秒）
——這些都是純邏輯驗證，跟真實硬體無關，先在這裡測過，等 Jetson/FCU 接線
好了之後，正式驗證只需要聚焦在**這裡測不到的部分**：真實 WiFi 現場延遲
數值、Jetson 原生安裝是否順利、FCU 序列埠通訊本身。

`mav_onboard_test.launch` 跟 `mav_onboard.launch` 的 args 介面完全一致，
從測試切到真實部署只是換一個 launch 檔名，中間的
`topic_tool`/`formation`/`velocity_cbf_generator` 這條核心邏輯鏈路完全
沒變過。

## 不在本次範圍內（留待之後）

- spec 4.1：`formation_node.cpp` 縮成 leader+2、V 字隊形、Laplacian 3x3
- spec 4.2：速度限幅修正（`velocity_cbf_generator_node.cpp`，編隊模式下
  `desired_vel_raw` 目前沒有 x/y/z 限幅，必須在 Day3 雙機試飛前完成）
- spec 4.3：動態隊形切換（stretch goal）
- spec 4.4 / Day2 / Day3：實際起飛流程、單機與雙機試飛、現場排練
