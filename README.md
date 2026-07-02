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
