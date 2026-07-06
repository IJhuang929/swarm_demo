# 現場確認事項清單（分散式機載電腦架構）

這份清單記錄分散式架構遷移計畫中，目前只能用假設值推進、需要現場/與老師
確認後才能定案的項目。每項都附上「目前假設」與「影響哪些檔案/決策」，方便
確認後回頭修改對應內容。

## 1. FCU 連接方式

- **待確認**：機載電腦與自己 FCU 是 UART 直連還是 USB 轉接？裝置路徑（如
  `/dev/ttyTHS1`）在重開機後是否固定不變？
- **目前假設**：有線 UART，固定路徑 `/dev/ttyTHS1:921600`
- **影響**：`catkin_ws/src/ncrl_formation/launch/mav_onboard.launch` 的
  `fcu_url` 預設值；`scripts/udev/99-swarm-telemetry.rules` 是否還需要（若
  是固定 UART 則不需要，若是 USB 序列埠則需要保留簡化版）

## 2. Jetson 系統版本

- **待確認**：JetPack/L4T 版本、Ubuntu 版本
- **目前假設**：Jetson 類 ARM64，Ubuntu 20.04 相容
- **影響**：`scripts/setup_onboard_native.sh` 裡 ROS Noetic apt 來源設定是
  否適用，mavros/mavros-extras/vrpn-client-ros 的 arm64 套件是否能直接
  `apt install`，或需要額外套件源/手動編譯

## 3. SSH/網路存取

- **待確認**：機載電腦上是否已能連 WiFi、是否已開 SSH server、帳號密碼/
  金鑰如何取得
- **目前假設**：可 SSH（Ubuntu-based L4T/JetPack 預設環境）
- **影響**：起飛流程步驟 2 的連通性檢查方式（`README.md` Day3 章節、
  `checklist.md` A4）

## 4. 現場 WiFi 環境

- **待確認**：demo 場地實際 WiFi 頻寬、延遲、干擾狀況，尤其兩台機載電腦
  同時傳輸時是否互相干擾
- **目前假設**：未知——列為驗證計畫中最關鍵的新風險項目
- **影響**：`checklist.md` A5、驗證計畫 2.2/2.6（pose topic 延遲/頻率是否
  在 `POSE_STALE_THRESHOLD`=0.5s 可接受範圍內）

## 5. Motive/VRPN 實際發布頻率

- **待確認**：Motive 端實際設定的 pose 發布頻率
- **目前假設**：100Hz
- **影響**：驗證計畫 2.2 的 `rostopic hz` 通過標準（≥ 發布頻率的 90%）

## 6. 機載電腦電源/開機流程

- **待確認**：飛行酬載供電下能否穩定跑 ROS+mavros（電量/發熱），開機到
  ROS 節點就緒所需時間
- **目前假設**：未知
- **影響**：起飛流程時序安排、`checklist.md` A6 飛前健康檢查項目

## 7. 地面站與機載電腦的時鐘同步

- **待確認**：是否已有 NTP/chrony
- **目前假設**：未知，若無則延遲量測需改用來回折半法而非絕對時間戳差
- **影響**：驗證計畫 2.2 的單向延遲量測方式
