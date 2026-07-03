# 現場起飛前 Checklist

分兩塊：軟體端（這個 repo 已經處理、只需要現場確認/填值）、實體飛機端（這
個 repo 管不到，要另外做）。每項都附詳細操作/理由在哪個檔案，這裡只列「要
確認什麼」，避免跟 `README.md` 內容重複維護。

## A. 軟體端檢查

### A1. Motive 端

- [ ] 確認現場 Ubuntu 版本、Motive 版本（Docker 內固定 Noetic，主機版本不
      影響，但要跑得動 Docker）
- [ ] Motive 校正相機
- [ ] 定義 3 個 rigid body：`LEADER`、`MAV1`、`MAV2`（命名大小寫需跟
      `formation_node.cpp`/`velocity_cbf_generator_node.cpp` 裡寫死的 topic
      一致，見下方 B1）
- [ ] Up Axis 設 Z-up
- [ ] 開 VRPN streaming，**port 設定為 3883**（`vrpn_client_ros` 這裡沒開放
      覆寫，設別的 port 會連不上且沒有明顯錯誤訊息，詳見 `README.md` Day2
      章節第 4 點）
- [ ] `vrpn_client_ros` 實際收到三個 rigid body 的 pose，且移動方向與實際
      一致（`rostopic echo /vrpn_client_node/<name>/pose` 現場核對）

（依據：`README.md` `## Day1 Go/No-Go 檢查清單`）

### A2. 網路端

- [ ] Ubuntu 筆電（跑這個 repo 的機器）與 Motive PC 網路互通
      （`ping <MotivePC_IP>`）
- [ ] Windows 防火牆開放 UDP 3883（Motive PC 那端）

（依據：`README.md` `## Day1 Go/No-Go 檢查清單`）

### A3. 地面站軟體端

- [ ] `roslaunch flight_control formation_cbf.launch` 帶正確的
      `vrpn_server:=<Motive PC IP>`（預設是 placeholder，一定要覆寫）
- [ ] 兩台 follower 各自的 `mav1_fcu_url`/`mav2_fcu_url` 指向正確的固定
      telemetry symlink（例：`/dev/mav1_telem:57600`），不是預設 SITL
      loopback
- [ ] 需要地面 QGC 監看時，`mav1_gcs_url`/`mav2_gcs_url` 帶上不同 UDP port
      避免衝突
- [ ] `scripts/udev/99-swarm-telemetry.rules` 已依現場實際查到的
      `ID_SERIAL` 填入並安裝（`sudo cp ... /etc/udev/rules.d/` +
      `udevadm control --reload-rules && udevadm trigger`），確認
      `/dev/mav1_telem`、`/dev/mav2_telem` 兩個固定路徑都存在
- [ ] `scripts/run_container.sh` 的 `--device=/dev/mav1_telem
      --device=/dev/mav2_telem` 能正常 passthrough 進 container
- [ ] 用 `start_demo_tmux.sh` 啟動（不要手動個別下指令），確認鍵盤面板：
      **只有 `s`（start）/`k`（kill，兩台廣播）/`g`（resume，需兩台各自連
      續健康滿 1.5 秒）這三個鍵有效**，`t`/`l`/`e`/`w`/`r`/`p` 是虛擬
      leader 的操作鍵，這個真機架構下完全無效（不會有任何效果，也不會讓
      系統卡住，現場情急按到不用緊張，但也別以為按了會發生什麼）

（依據：`README.md` `## Day2：真實硬體接線`，含「鍵盤面板：這個真機架構
下哪些鍵有效」與「`k` 的觸發範圍：廣播給兩台，不是選擇性的」兩小節）

## B. 實體飛機 / 飛控端 Checklist

這塊涵蓋**這個 repo 管不到、但沒做飛機就飛不起來**的事——反光球黏貼、PX4
飛控本身的參數、RC 與軟體之間的優先權、telemetry 配對確認。

具體數值大多**依你實際的機型、PX4 韌體版本、球場環境而定**，這裡先列出要
查/要設的參數名稱，數值留 TODO——寫死一個猜測值風險比留白更大。

### B1. 反光球 / Rigid Body 黏貼（每台飛機都要做）

- [ ] 每台飛機（LEADER、MAV1、MAV2）至少貼 4 顆反光球，非對稱排列（不要
      對稱或跟另外兩台的排列雷同）——Motive 靠球的相對幾何辨識剛體，對稱
      排列容易鏡像誤判，跟其他機身排列雷同容易讓 Motive 認錯是哪一台
- [ ] 球位避開槳葉旋轉範圍、避開機身自遮擋角度（螺旋槳、腳架、GPS 天線
      下方等常見遮擋處）
- [ ] 三台都貼好後，在 Motive 裡個別定義 rigid body 並確認命名跟
      `formation_node.cpp`/`velocity_cbf_generator_node.cpp` 裡寫死的 topic
      一致（**大小寫需完全相同**）：`LEADER`、`MAV1`、`MAV2`
- [ ] 起飛前做「抖動測試」：手持每台飛機在場地內晃動/翻轉，確認 Motive
      的 track 不會掉（不會出現瞬間 lost tracking 又重新抓到不同 ID 的情況）

### B2. PX4 飛控參數 — 外部視覺融合（每台 follower 都要做，leader 不需要）

`topic_tool` 只負責把 mocap pose 轉發到 `mavros/vision_pose/pose`——**飛控
本身要另外設定參數才會真的把這筆資料融合進位置估計**，這件事完全在這個
repo 之外，要用 QGroundControl（或其他 PX4 參數工具）連到每台 follower 飛
控個別設定：

- [ ] `EKF2_AID_MASK` — 開啟 external vision position（依 PX4 韌體版本，
      bitmask 對應的 bit 位不同版本會變，數值請對照你實際安裝的韌體版本
      的官方文件，TODO）
- [ ] `EKF2_HGT_MODE` — 高度來源是否要切成 Vision（TODO，依你是否也要用
      mocap 的 z 軸資料）
- [ ] `EKF2_EV_DELAY` — 外部視覺資料的延遲補償（ms），需要用你實際的
      mocap→ROS→mavros 傳輸鏈路量測，不能用預設值（TODO）
- [ ] `EKF2_EVP_NOISE` / `EKF2_EVA_NOISE` — 外部視覺 position/angle 的雜訊
      設定（TODO，依 Motive 定位精度）
- [ ] 設完後起飛前用 QGC 的 MAVLink Inspector 或 `rostopic echo
      mavros/local_position/pose` 確認飛控吐出來的估計位置跟 Motive 給的
      pose 一致（同方向、同尺度），不是各算各的

**沒做這一步的後果**：OFFBOARD 速度控制送出去，飛控完全不理，或用錯誤的
內部估計位置在動——不是這個 repo 的程式邏輯錯，而是飛控端沒有把資料接進去。

### B3. PX4 飛控參數 — RC 與軟體 AUTO.LOITER/OFFBOARD 的優先權

目前 `velocity_cbf_generator_node.cpp` 的 fail-safe 是呼叫
`mavros/set_mode` 切到 `AUTO.LOITER`（`include/flight_control/failsafe.h`
的 `call_failsafe_hold()`）。這個軟體邏輯**假設飛控本身允許外部程式切換飛
行模式、且不會被 RC 設定擋下來**——這件事要在飛控參數層級確認，repo 裡完
全沒有處理：

- [ ] `COM_RC_IN_MODE` — RC 是否為必要輸入（如果設成「no RC required」但
      現場其實想保留 RC 覆蓋能力，行為會跟預期不同，TODO 依你的安全策略
      決定）
- [ ] `NAV_RCL_ACT`（或對應版本的 RC-loss action 參數）— follower 的
      telemetry/RC 訊號中斷時飛控自己會做什麼，跟這個軟體的 `AUTO.LOITER`
      fail-safe 是兩條獨立的保護機制，要確認不會互相打架（TODO）
- [ ] 確認操作者手上的 RC 是否對每台 follower 都有實體 kill switch／模式
      切換，且**實際測試過 RC 切換的優先權高於軟體 OFFBOARD**（現場真正
      出狀況時，人手動介入的通道不能被軟體卡住）——這件事必須靠地面現場
      實測驗證，不是讀參數表就能確認

### B4. Telemetry Radio 與實體飛機配對確認

`scripts/udev/99-swarm-telemetry.rules` 解決的是「同一顆 telemetry 模組每
次插上都固定成同一個 `/dev/mav1_telem` / `/dev/mav2_telem`」，但**沒有任何
步驟確認這顆模組配對到的真的是你要當 MAV1 的那台飛機**：

- [ ] 兩顆 telemetry 模組分別插上要當 MAV1、MAV2 的飛機（機載端），地面
      端接上筆電後，個別確認 `/dev/mav1_telem` 對應的 `MAV1/mavros/state`
      真的顯示 `connected: true`，且對應的是你預期的那台實體飛機（例如
      手動晃動那台飛機、確認 `MAV1/mavros/local_position/pose` 有對應反應）
- [ ] 貼標籤／做記號，避免現場排線時把兩顆模組插反（配對錯誤不會有任何
      程式面的錯誤訊息，只會變成「操作 MAV1 的指令實際上飛到另一台」）

---

**核對範圍說明**：以上是根據目前 repo 程式邏輯（`topic_tool`、
`velocity_cbf_generator_node.cpp` 的 fail-safe、`vrpn_client_ros`/mavros 串
接方式）反推出「飛控端需要配合什麼」列出的清單，不是照抄 PX4 官方文件的
完整外部視覺整合教學。實際飛行前建議對照你使用的 PX4 韌體版本的官方
external vision fusion 文件，逐項核對本清單裡標 TODO 的數值。
