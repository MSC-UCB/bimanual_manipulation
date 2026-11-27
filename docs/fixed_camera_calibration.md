# 固定相機 ChArUco 校正（第一輪整合）

兩台固定相機共用姿態採集請使用新增的 [dual-camera 入口](dual_camera_calibration.md)；本頁原單相機流程保持不變。

新增功能只使用 fixed RGB、CameraInfo 及右臂末端 TF。沿用官方
ROS-Industrial 1.2.0 detector、collector、RViz panel 與 GUI solver；不包含
自動移動、手指控制、點雲、腕部相機或自訂 solver。既有 launch 與
`config/cameras.yaml` 不變。校正入口不啟動任何相機或機器人 driver。

## 現況與限制

| 介面 | 原始碼核對結果／現場待驗證事項 |
| --- | --- |
| 相機 | 現有設定 fixed D415、serial `347322060270`，640×480×30；現場重新確認 serial |
| RGB | `/camera/fixed/color/image_raw`；原始未旋轉影像 |
| CameraInfo | `/camera/fixed/color/camera_info`；RealSense 4.58.4 `rs_node_setup.cpp` 建立 `~/color/camera_info`，配合現有 namespace/name；現場確認 header、K、D、解析度 |
| optical frame | 必須由實際 Image/CameraInfo header 確認，作為必要的 `camera_frame` 參數；不硬編碼 |
| world | `dual_crx.urdf.xacro` 的 root，與左臂 base 重合；右臂 base xyz=`0.03058936 -0.91156264 0.00873476` m，rpy=`0.00994493 -0.01029918 -1.54694055` rad |
| 板子 mount | `right_ee_mount` 與模型 `right_flange` 為 identity；不是旋轉過的 `right_fanuc_flange`，也不是 `right_tcp` 或手掌 |
| 姿態 | `/crx5ia/right/joint_states` → joint merger → FK → `world → right_ee_mount`；composite description 使用相同 arm model |
| 既有相機 TF | 原 cameras.yaml 未啟用 `publish_tf`；專用 `fixed_camera_calibration_camera.yaml` 開啟內部 TF，不發布 world 外參 |

唯讀路徑是 `dual_crx_control single_arm.launch.py prefix:=right_ mock:=false
read_only:=true control:=none`。其 `motion_control=0`，不啟動
forward_position_controller、interpolation node、motion sender 或 Sharpa SDK。
`single_arm_hand.launch.py` 即使唯讀仍會啟動手部 backend，故本流程用 arm-only。

**仍有 Stream Motion 通訊。** `fanuc_client.cpp::startRealtimeStream()` 會送
stop/start、GPIO/force-sensor 設定，並建立 feedback loop；`sendCommand()` 仍送
protocol packets，但 motion-control flag 為 0。這不是完全被動的 socket，也不是
零封包模式。此路徑不呼叫 `startRMI()`／`STREAM_MOTN` 程式來取得運動控制權。
示教器 jog 與回饋能否同時工作仍須現場確認，不能由 `read_only` 名稱推論。
不另寫驅動、不修改上游；若現場仍需啟動運動程式才能回饋，先記錄限制。
joint merger 會重新發布關節值，所以 TF timestamp 新鮮也不能證明硬體回饋未中斷；
採集時須監看 driver 連線及實際 joint feedback，異常即停止採集。

## 官方依賴安裝（獨立 workspace）

已核對下列版本與 commit；第三方原始碼不放入 bimanual repository：

| repo | tag | commit |
| --- | --- | --- |
| industrial_calibration_ros2 | 1.2.0 | `35e9d32e3dd3dca82e05e68ac8ac6e59b7220c04` |
| industrial_calibration | 1.2.0 | `3eb3b7897b2fa0aa1577fb024cd6e9ec2a9bba79` |
| ros_industrial_cmake_boilerplate | 0.5.4 | `ae129076951b74096e435d77bc4bf0c0fbbee2d5` |
| boost_plugin_loader | 0.2.1 | `02a5e7de235b717a13ea250b9de36871cd69d2db` |

在新的 terminal 使用系統 ROS/Python，不啟用 Conda：

```bash
source /opt/ros/jazzy/setup.bash
export CALIB_WS="$HOME/ws_fixed_camera_calibration"
mkdir -p "$CALIB_WS/src"
cd "$CALIB_WS"
# 初次安裝 clone；重跑時保留既有 checkout，先確認版本與 local changes。
if [ ! -d src/industrial_calibration_ros2 ]; then
  git clone --branch 1.2.0 https://github.com/ros-industrial/industrial_calibration_ros2.git src/industrial_calibration_ros2
fi
vcs import src < src/industrial_calibration_ros2/dependencies.repos
vcs export --exact src > versions.repos
# 先檢視系統依賴；本功能只用 2D，無需 upstream 3D collector 的 Open3D。
rosdep check --from-paths src --ignore-src --skip-keys python3-open3d
# 若缺套件再安裝。Noble 的 python3-open3d rosdep key 標為 unavailable，故跳過。
rosdep install --from-paths src --ignore-src -r --skip-keys python3-open3d
colcon build --executor sequential --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DPython3_EXECUTABLE=/usr/bin/python3 -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DINDUSTRIAL_CALIBRATION_BUILD_EXAMPLES=OFF \
  -DINDUSTRIAL_CALIBRATION_ENABLE_TESTING=OFF
source install/setup.bash
ros2 pkg executables industrial_calibration_ros
```

不自行升級 OpenCV。此整合核對的是 Ubuntu Noble 系統 OpenCV 4.6.0 與
`cv2.aruco.CharucoBoard_create`（與官方 1.2.0 C++ `CharucoBoard::create` 一致）。
若環境中的 Python OpenCV 與 C++ 不同，先修正環境，勿混用 legacy pattern。
保留 `versions.repos`、`cv2.__version__`、build log 作為建置版本紀錄。

建置 bimanual（在原本 workspace 中）：

```bash
source /opt/ros/jazzy/setup.bash
cd /home/hao-fang/ws_fanuc
colcon build --symlink-install --packages-select bimanual_manipulation
```

`industrial_calibration_ros` 是 optional feature，未列為普通 bimanual 的強制依賴；
只有啟動新校正 launch 時檢查，缺少時會提示安裝文件。
`message_filters`、`std_srvs` 為 input adapter 的 ROS 直接依賴。

## 板子設定

先複製 `config/fixed_camera_charuco.yaml` 到 session 目錄並回填實測尺寸。
範例為 **5 cols × 7 rows squares**、DICT_5X5_100（enum 5）、square 0.035 m、
marker 0.026 m；這是參考 repo 的板子尺寸，未認定現場同一塊板。
`rows/cols` 不是內角點數。單位為公尺，marker 必須小於 square。

可採用既有板，逐一比對方格數、dictionary、角點 IDs、座標方向及實測邊長。
若要重印，用同一系統 OpenCV 產生影像：

```python
import cv2
import yaml
cfg = yaml.safe_load(open('measured_charuco.yaml'))['target_finder']
board = cv2.aruco.CharucoBoard_create(
    cfg['cols'], cfg['rows'], cfg['chessboard_dim'], cfg['aruco_marker_dim'],
    cv2.aruco.getPredefinedDictionary(cfg['dictionary']))
cv2.imwrite('charuco.png', board.draw((cfg['cols'] * 300, cfg['rows'] * 300)))
print(board.chessboardCorners)  # 核對 IDs 與板子座標（x 向右、y 沿 rows）
```

影像像素數不是列印實體尺寸。以指定 square size 排版、100% 列印，貼到硬板後
重新量測並回寫 YAML。不同 OpenCV 版本產生的 legacy pattern／角點方向不能
假定一致；尤其偶數 rows 的板。板必須全程剛性固定於右臂末端。

## 分開啟動及第一筆資料

所有 terminal source 相同 ROS、bimanual 與校正 workspace，使用一致 ROS_DOMAIN_ID。
以下示範使用 `CALIB_WS` 與 `SESSION`；每個 terminal 重新設定相同的值：

```bash
source /opt/ros/jazzy/setup.bash
source /home/hao-fang/ws_fanuc/install/setup.bash
export CALIB_WS="$HOME/ws_fixed_camera_calibration"
source "$CALIB_WS/install/setup.bash"
export SESSION="$HOME/calibration/fixed_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$SESSION"
# 其餘 terminal 的 SESSION 請設成同一個實際路徑，勿再次執行 date 建新目錄。
cp /home/hao-fang/ws_fanuc/src/bimanual_manipulation/config/fixed_camera_charuco.yaml "$SESSION/measured_charuco.yaml"
# 編輯此檔回填實測尺寸，再開始。
```

Terminal A：fixed-only camera（現有相機若已啟動，不要重複啟動）：

```bash
ros2 launch bimanual_manipulation cameras.launch.py \
  enable_fix_camera:=true enable_wrist_camera:=false \
  camera_config:=/home/hao-fang/ws_fanuc/src/bimanual_manipulation/config/fixed_camera_calibration_camera.yaml
```

Terminal B：右臂唯讀（現有 TF/driver 若已啟動，不要重複啟動）：

```bash
ros2 launch dual_crx_control single_arm.launch.py \
  prefix:=right_ mock:=false read_only:=true control:=none rviz:=false
```

Terminal C：檢查相機資料與 jog 回饋：

```bash
ros2 topic echo /camera/fixed/color/image_raw --field header --once
ros2 topic echo /camera/fixed/color/camera_info --once
ros2 topic hz /crx5ia/right/joint_states
ros2 run tf2_ros tf2_echo world right_ee_mount
# 另開 terminal：核對相機 root → optical 的內部 TF（frame 名稱取自實機）。
# ros2 run tf2_ros tf2_echo <fixed camera root link> <optical frame>
ros2 control list_controllers -c /crx5ia/right/controller_manager
```

只應有 joint_state_broadcaster 與 force_torque_sensor_broadcaster active。
示教器 jog 時末端 TF 應更新；板子停穩後才採集。
確認相機 serial、解析度、K/D、header frame、stamp 與 TF 的 clock 一致。
不得用 viewer 旋轉過的影像搭配原 CameraInfo。

Terminal D：填入上一步核對的 optical frame，啟動新入口：

```bash
export CAMERA_FRAME='填入實際 optical frame'
ros2 launch bimanual_manipulation fixed_camera_calibration.launch.py \
  camera_frame:="$CAMERA_FRAME" \
  target_config:="$SESSION/measured_charuco.yaml" save_path:="$SESSION" \
  image_topic:=/camera/fixed/color/image_raw \
  camera_info_topic:=/camera/fixed/color/camera_info \
  camera_mount_frame:=world target_mount_frame:=right_ee_mount
```

可用 `headless:=true` 關閉 RViz。RViz 使用官方採集面板及 ChArUco overlay。
此入口固定為 static camera：collector 的 base=world、tool=right_ee_mount；
不是可切換的腕部校正入口。

停穩後按官方面板的 observation 按鈕，或：

```bash
ros2 service call /fixed_camera_calibration/trigger std_srvs/srv/Trigger '{}'
# 必須看到官方 collector 的 "Observation added"；trigger success 只表示已送出。
ros2 service call /fixed_camera_calibration/save std_srvs/srv/Trigger '{}'
```

Save response 會給出 `$SESSION/YYYY-MM-DD_HH:MM:SS`。
檢查 `cal_data.yaml` 有一筆 data、`images/0000.png` 可讀，及
`poses/0000.yaml` 的 xyz (m) + qxyzw，方向為 **world_T_right_ee_mount**。
影像為去畸變 BGR，且保留原始 Image timestamp；pose 不是 camera pose。
同一秒不要連按 Save（官方以秒為資料夾名稱）；Save 不會清除已收集的資料。

### 時間、內參與失敗處理

官方 `data_collection_node.py` 在 image.header.stamp 查詢
`lookup_transform(base, tool, stamp, timeout=1s)`；沒有退回 latest TF。
其單執行緒 callback 等待期間不能保證接收新 TF，因此 input adapter 在發送前先做
不等待的同 timestamp lookup。若 TF 尚未到達，拒絕本次，待回饋追上後重按。
兩個 TF buffer 獨立，仍須以 collector log 及真正儲存的檔案確認，不能把面板計數
當成成功保存數。TF interpolation 不等於硬體同步，停穩採集不可省略。

官方 trigger 原本只檢查「最後成功偵測影像的 age」，無 CameraInfo 配對且可能
保留先前 target。故本入口直接組合官方 detector/collector，僅替換 input/trigger：

- exact timestamp 配對原始 Image/CameraInfo；檢查 frame、解析度、K、D；不接受
  ROI/binning 或不支援的畸變模型，內參改變後須重新開始 session。
- 用 `cv2.undistort(raw, K, D, newCameraMatrix=K)` 去畸變，輸出大小不變。
  **這裡 K 是明確選定的輸出 pinhole matrix**，不直接把 raw pixels 當成 rectified。
  不使用其他 rectified topic 的 P，也不旋轉、裁切或縮放影像。
- trigger 在當前配對影像重新檢查至少 4 個非共線 ChArUco corners；無 target、
  stale/future/zero stamp、無 TF、collector 未就緒、重複同一張影像都拒收。
  `max_image_age` 預設 0.5 秒，可調小；其為影像容許 age，並非同步精度宣稱。
- `$SESSION/input_records/<stamp_ns>.yaml` 記錄每筆送出的 timestamp、frame、raw K/D、
  選定輸出 intrinsics 與板子設定。其 status 明示 submitted_not_confirmed_saved；
  不是官方保存回執，也不會自動與官方編號建立未經確認的一對一關係。

overlay 使用官方 detector 的最近成功影像，target 消失時畫面可能停留；不能因此
認定仍可採集。trigger 檢查當前影像，不會採用 detector 的舊快取。

## 官方 GUI 求解與保存

第一筆資料核對後，採約 25–30 個姿態（多軸旋轉、位置與畫面覆蓋有變化）。
數量不是精度保證。保留另外數個未參與求解的姿態做獨立驗證。

官方 RViz panel 的 solver 或獨立 GUI 均可使用。建議獨立 GUI 以避免在求解時
附帶發布 preview TF：

```bash
ros2 run industrial_calibration industrial_calibration_extrinsic_hand_eye_calibration_app
```

這是從官方 `gui/CMakeLists.txt` 核對的 executable（上游文件部分拼成 extrnisic）。
載入官方 `cal_data.yaml`，設定：

1. **Static camera 必須勾選**。官方 panel 預設未勾選；本 launch 的 collector
   方向已固定，但 GUI 仍要由 configuration 指定 `static_camera: true`。
2. ChArUco 設定與 measured YAML 完全一致。
3. Pinhole `fx/fy/cx/cy` 使用 input_records 中的 `intrinsics`。
4. 兩個合理初值：`camera_mount_to_camera_guess = world_T_optical`、
   `target_mount_to_target_guess = right_ee_mount_T_board`。按現場大略位置與座標軸
   量測平移、旋轉，填入 GUI transform dialog；不要假設 GUI 能自動推算，也不要
   把未知 identity 當成已知初值。以 m、qx/qy/qz/qw 表示，quaternion 必須正規化。

也可以自建官方 configuration YAML，包含 `intrinsics`、`target_finder`、上述兩個
`*_guess` pose mapping (x/y/z/qx/qy/qz/qw)、`homography_threshold: 2.0` 與
`static_camera: true`；threshold 需依影像檢視，不是合格標準。
執行求解後 Save calibration 保存**官方 YAML**，並記錄 GUI residual、收斂、
資料覆蓋與排除 observations 的原因。

約束：`world_T_mount(i) × mount_T_board = world_T_camera × camera_T_board(i)`。
結果 `camera_mount_to_camera` 為 world_T_optical；`target_mount_to_target` 為
mount_T_board，不是 flange→Sharpa，也不會估計桌面或左右臂 base calibration。
僅收斂不代表校正合格。

## 外參發布與後續驗收（本輪不自動接入）

本輪沒有 runtime 外參 publisher／舊 JSON importer。求解、保存後才由使用者
明確選擇結果；不自動掃描或發布 identity。
官方 RViz panel 在完成求解時會發布 `camera_frame + _calibrated` 及
`target_frame + _calibrated` **preview frames**，不接管原相機 optical frame。
獨立 GUI 不會發布這些 TF。

後續若要接入 runtime，保留 RealSense 內部 TF，依實際 root_T_optical 計算：
`world_T_root = world_T_optical × inverse(root_T_optical)`。
由唯一 publisher 發布 world→camera root；不可直接給既有 optical frame 第二個
parent，並檢查 cycle、parent/child、m/rad、serial、來源與重新載入後代表點一致。

已有的 `camera_extrinsics_20261107_640x480.json` 不假定在本機，也不修改。
其 T_world_cam 是 optical→world；640×480 K 後填，外參原搭配 1280×720，不能
宣稱在 640×480 重校正。converged=true / residual_px=0.886 是原紀錄，並非獨立
精度；仍需確認相機未移動、world 未變更及當前 CameraInfo。

現場驗收待辦：

- 驗證示教器 jog 與唯讀 feedback 可並行，無 motion controller／sender。
- 核對實機 serial、內參、frame、板子尺寸與 IDs；成功保存第一筆真實影像/pose。
- 測試移除板子、停止相機、缺少 TF，確認 trigger 拒絕且 observation 不增加。
- 用未參與求解的姿態，比較 camera 觀測 board 與 FK 預測 board，記錄平移、旋轉、
  重投影誤差。桌面相對位置可做獨立檢查；不聲稱同時估計桌面。
- 完成顯式載入、唯一 TF publisher 與保存/重載代表點一致的後續測試。

## 本次離線驗證（2026-11-11）

- 在 `/tmp/task03-calibration-ws` 以系統 Python 3.12、OpenCV 4.6.0 成功建置上述
  4 個固定版本官方 packages；無系統升級。第一次 CMake 誤選使用者 Python 3.10，
  指定 `Python3_EXECUTABLE=/usr/bin/python3` 後成功，已反映在安裝指令。
- bimanual 另建置於 `/tmp/task03-bimanual-build`／`/tmp/task03-bimanual-install`，
  保留原 workspace install。已安裝的 launch `--show-args` 正常。
- 新 input/launch 測試 13 項，加上既有相機、模型、single-side、gain routing 測試，
  共 **64 passed**。修正 CameraInfo NumPy scalar 的 YAML 序列化後，新測試重跑通過。
- localhost ROS domain 193 的合成測試通過：官方 detector 輸出 overlay，collector
  保存一筆去畸變 PNG 與 pose；驗證平移 `(1.2, -0.4, 0.8)` m、z 軸旋轉 90°，
  正確保留 world→mount 方向，保存影像與預期去畸變結果逐像素相同。
- 無影像、無 TF、同一張影像重送、stale、未配對 CameraInfo、無 target 均拒收；
  observation 數仍為 1。未啟動 robot/camera driver。
- 本機暫存報告：`/tmp/fixed-camera-synthetic-peskm864/validation.json`，包含資料路徑。
  這些是**合成測試資料，不是實體校正結果**。
- 官方獨立 GUI 可用 Qt offscreen 啟動。RViz 需 X/GLX display，本環境沒有 display，
  因此無法完成其畫面／互動驗收；有桌面的 terminal 使用預設 GUI，無桌面用
  `headless:=true`。此限制不影響已通過的採集／保存測試。

重跑測試（先 source ROS、bimanual 與已建置的校正 workspace）：

```bash
cd /home/hao-fang/ws_fanuc
python3 -m pytest -q src/bimanual_manipulation/test/test_fixed_camera_calibration.py
ROS_DOMAIN_ID=193 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 src/bimanual_manipulation/test/check_fixed_camera_calibration_ros.py
```

測試 domain 必須與現場 hardware 分開。程式結束會停止自己啟動的校正節點。
實體板尺寸、jog 回饋、第一筆實機 observation、多姿態求解與 hold-out 誤差尚未驗收。

## 來源

- [官方 ROS utilities 1.2.0](https://github.com/ros-industrial/industrial_calibration_ros2/tree/1.2.0)
- [官方 core/GUI 1.2.0](https://github.com/ros-industrial/industrial_calibration/tree/1.2.0)
- [官方文件](https://ros-industrial.github.io/industrial_calibration/)
- [整合參考 README B](https://github.com/MrSingleFXE/sharpa_deploy_bridge#b-相机标定industrial_calibration--charuco相机移动后重做)

僅參考流程及示例尺寸，未複製 reference repo 的 CLI、solver 或安裝程式。
