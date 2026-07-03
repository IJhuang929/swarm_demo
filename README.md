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

## 不在本次範圍內（留待之後）

- spec 4.1：`formation_node.cpp` 縮成 leader+2、V 字隊形、Laplacian 3x3
- spec 4.2：速度限幅修正（`velocity_cbf_generator_node.cpp`，編隊模式下
  `desired_vel_raw` 目前沒有 x/y/z 限幅，必須在 Day3 雙機試飛前完成）
- spec 4.3：動態隊形切換（stretch goal）
- spec 4.4 / Day2 / Day3：實際起飛流程、單機與雙機試飛、現場排練
