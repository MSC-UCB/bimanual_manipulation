# 雙相機 Trigger／Save：固定相機與手腕相機

同一次 Trigger 保存左右影像與各自影像時間的機器人姿態，Save 輸出兩份官方
求解器資料集。`mounting_mode:=wrist` 用於左右手腕相機；預設 `static` 保留
原固定相機操作。此入口不啟動硬體 driver，也不發布機器人指令。

| 模式 | 板子放置 | 左資料的 TF | 右資料的 TF | GUI Static camera |
|---|---|---|---|---|
| `wrist` | 桌面固定，整段採集不移動 | 左 base → 左末端 | 左 base → 右末端 | 取消勾選 |
| `static` | 右末端固定 | 左 base → 右末端 | 左 base → 右末端 | 勾選 |

表格使用預設 frame；相機的 optical frame 不等於其安裝末端 frame。
原 `fixed_camera_calibration.launch.py` 與其 topic/service 保持原樣。

## 現場操作

手腕模式：將相機剛性固定於各自手腕，板子固定桌面；採集期間板子相對
`reference_frame` 必須不動，不需先精準量出板子在 base 中的位置。
固定相機模式：固定兩台相機，板子剛性固定於指定末端。

確認影像、CameraInfo 與機器人 TF 已啟動，左右 base 已連接校正好的 TF。
使用量測過的板子 YAML；範例 `config/fixed_camera_charuco.yaml` 的尺寸不能直接
視為現場板子尺寸。

每個 terminal 使用相同 ROS domain，並 source 相同環境：

```bash
source /opt/ros/jazzy/setup.bash
source /home/hao-fang/hugs-workspace/third_party_build/fixed_camera_calibration_ws/install/setup.bash
source /home/hao-fang/ws_fanuc/install/setup.bash
export ROS_DOMAIN_ID=87
```

第二行是本次恢復建置的官方 1.2.0 workspace，與原 ROS／robot workspace 分開；
沒有安裝或升級系統套件。更換主機時依
[單相機校正文件](fixed_camera_calibration.md) 的固定版本建置步驟準備依賴。

啟動手腕相機採集；把 target_config 換成實際板子設定，save_path 必須是新目錄：

```bash
ros2 launch bimanual_manipulation dual_camera_calibration.launch.py \
  mounting_mode:=wrist \
  target_config:=/absolute/path/to/measured_charuco.yaml \
  save_path:="/home/hao-fang/hugs-workspace/outputs/wrist_camera_calibration_$(date +%Y%m%d_%H%M%S)" \
  reference_frame:=left_base_link \
  left_camera_mount_frame:=left_ee_mount \
  right_camera_mount_frame:=right_ee_mount
```

`reference_frame` 是板子保持不動的參考框架；左右 `camera_mount_frame` 是各相機
剛性固定的末端。這三個參數只用於 wrist 模式。原本的 `camera_mount_frame` 與
`target_mount_frame` 則只用於 static 模式，手腕模式不需設定它們。

固定相機的既有指令也可繼續使用（預設 `mounting_mode:=static`）：

```bash
ros2 launch bimanual_manipulation dual_camera_calibration.launch.py \
  target_config:=/absolute/path/to/measured_charuco.yaml \
  save_path:="/home/hao-fang/hugs-workspace/outputs/dual_camera_calibration_$(date +%Y%m%d_%H%M%S)" \
  camera_mount_frame:=left_base_link \
  target_mount_frame:=right_ee_mount
```

預設左右影像為 `/camera/wrist_left/color/image_raw`、
`/camera/wrist_right/color/image_raw`；CameraInfo 與 optical frame 使用對應 role。
Topic 名稱不決定校正模式，模式由 `mounting_mode` 指定。
可用 `left_image_topic`、`left_camera_info_topic`、`left_camera_frame` 及相應
`right_*` 參數覆寫。`headless:=true` 可關閉 RViz。

1. 用既有示教器／手動導引改變左右手腕姿態；wrist 模式保持桌面板子不動，
   static 模式則由末端帶動板子。
2. 兩台都能看清板子後，讓兩隻手與板子停穩。
3. 在 RViz 共用採集面板按 Trigger，或執行下列 service。只有回覆
   `success: true` 及 `Both cameras saved and verified; pair N` 才算成功一筆。
4. 變換位置、距離與多軸傾斜，重複採集。
5. 按 Save，或呼叫 save service，輸出左右兩份求解資料集。

```bash
ros2 service call /dual_camera_calibration/trigger std_srvs/srv/Trigger '{}'
ros2 service call /dual_camera_calibration/save std_srvs/srv/Trigger '{}'
```

每個成功 Trigger **已經將左右影像與姿態寫入磁碟並讀回驗證**。Save 用來整理
目前所有完整配對成求解器格式；重複 Save 產生新的 export，不覆寫之前的結果。
即使尚未按 Save，已成功的原始配對檔仍在 captures/ 中；節點重新啟動不自動恢復
舊 session，避免混用板子／相機內參。可用下面的離線指令重新輸出已保存的配對：

```bash
# 在已 source 上述環境的 terminal，替換 SESSION 的實際路徑。
SESSION=/absolute/path/to/the/session /usr/bin/python3 - <<'PY'
import json, os
from pathlib import Path
from bimanual_manipulation.dual_camera_calibration import export_pairs
root = Path(os.environ['SESSION'])
print(export_pairs(root, json.loads((root / 'pairs.json').read_text())['pairs']))
PY
```

Trigger／Save 不強制最低筆數。可先用約 10 個多樣姿態求解，另外收 3 個獨立姿態驗證。
手腕模式下兩隻手都需累積不同位置與多軸旋轉姿態；不必每次同步移動，但不能
讓其中一隻手整段採集都保持同一姿態。為避免驗證姿態混入
求解資料，使用兩個新 session 目錄分別採集 fit 和 validation；兩次之間保持相機
與板子安裝不變。姿態數量不是精度保證，以獨立誤差判斷是否補採。

## 資料與配對語意

```text
session/
  session.json                 # 板子 hash、參數、參考 frame
  pairs.json                   # 唯一有效配對清單；只包含 complete pairs
  captures/0001/
    pair.json                  # 兩邊時間戳、內參、TF、檔案 hash 或失敗原因
    left/<official timestamp>/ # 官方 cal_data.yaml + images/ + poses/
    right/<official timestamp>/
  exports/<unique id>/
    pairs.json                 # export index 與原始 pair 的對應
    left/calibration_context.json # 模式、TF frame、相機內參（右側也有）
    left/cal_data.yaml         # 左相機求解資料集
    left/images/ ... left/poses/
    right/cal_data.yaml        # 右相機求解資料集
    right/images/ ... right/poses/
  latest_export.json           # 只有左右 export 都完成才更新
```

兩邊各自做 Image/CameraInfo exact timestamp 配對、去畸變、板子偵測及影像時間 TF
查詢。預設影像年齡最多 0.5 s、兩台時間差最多 0.1 s，可用 `max_image_age` 與
`max_pair_skew_s` 設定。各自的時間戳都保留；Trigger 時相機與板子應停穩。
每筆 `calibration.pose_parent_frame`／`pose_child_frame` 明確定義 `T_base_mount`；
wrist 模式左右分別查詢與保存自己的末端 TF，不會共用右手姿態。

一邊缺圖、沒有板子、沒有 TF、時間差過大或影像重複時，整筆拒收，不呼叫任何
相機的官方 collector。兩邊預檢成功後，直接呼叫原官方 `DataCollector.img_cb`
及 `save_cb`，檢查實際 append 數量、PNG 像素與保存的 pose。
如果右邊保存失敗而左邊已有檔案，該次仍記為 rejected；左邊檔案留作診斷，
不會進入 pairs.json 或任何正式 export。下一次成功拍攝可以繼續。

一次 Trigger 的回覆代表兩邊都持久保存完成，不是僅表示影像已發布。
同一個單執行緒 ROS executor 負責左右訂閱、Trigger 和 Save，避免配對期間
latest image 被覆換或多個採集／Save 同時修改 session。

## 求解

Save 回覆的是 export 根目錄。啟動原官方 GUI：

```bash
ros2 run industrial_calibration industrial_calibration_extrinsic_hand_eye_calibration_app
```

分別載入 `<export>/left/cal_data.yaml` 與 `<export>/right/cal_data.yaml`。
手腕模式取消勾選 **Static camera**，固定相機模式勾選；各自填入相機內參及
同一塊量測板設定。`calibration_context.json` 保存模式、frame 與內參供核對，
是給人讀的附加紀錄，GUI 不會自動載入此檔切換模式。

手腕模式的初始猜測是「該側末端 → camera」及「reference_frame → 板子」；
求解結果為該側末端到相機 optical frame 的固定外參。板子位置由求解器一起估計。
固定相機模式的初始猜測與原手眼流程相同。
兩台各自求解；共用 Trigger 不代表同一組內參或同一個外參。
RViz 面板在這個入口用於 Trigger／Save，求解請使用上述獨立 GUI 並明確選左右資料。
本次只完成採集與輸出，未自動發布校正結果或改動下游抓取 pipeline。

## 實作邊界與驗證

新增 `dual_camera_calibration.py`、dual launch 與 RViz 設定。沿用既有單相機
影像驗證函式、系統 OpenCV，以及已安裝的 ROS-Industrial 1.2.0 collector。
新入口用 per-camera buffer 直接執行官方 callback，不修改第三方來源；
`CollectorBuffer` 的欄位契約以官方 pinned commit
`35e9d32e3dd3dca82e05e68ac8ac6e59b7220c04` 核對。
export 複製已驗證的原始 PNG／pose，生成相同 `cal_data.yaml` schema。

測試使用隔離 ROS domain 與合成 ChArUco 影像，包含左右不同影像時間／不同 TF、
逐像素保存驗證、缺影像／TF／板子、過期／重複／過大時差、單邊磁碟失敗、恢復、
檔案遭修改與配對 export。這些是軟體採集驗證，沒有移動真實機器人，也不是實體
外參精度或 GUI 點擊驗收。

```bash
cd /home/hao-fang/ws_fanuc/src/bimanual_manipulation
ROS_DOMAIN_ID=194 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  /usr/bin/python3 -m pytest -q test/test_fixed_camera_calibration.py test/test_dual_camera_calibration.py
ROS_DOMAIN_ID=195 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  /usr/bin/python3 test/check_dual_camera_calibration_ros.py \
  --mounting-mode wrist --output /tmp/wrist-camera-ros-NEW-RUN
```

### 固定相機版本既有驗證紀錄（2026-11-27）

- 單／雙相機校正測試：27 passed。
- 已安裝官方 collector 的 ROS 整合測試：2 筆完整配對，8 種拒收情境，
  左右預覽、影像像素及各自影像時間 TF 均通過。
- 已安裝 headless launch：服務可用、缺影像正確拒收、正常關閉，未啟動硬體 driver。
- 原單相機 launch 與官方 collector：合成影像採集回歸通過。
- 排除既有 `test/test_right_bridge.py` 後：89 passed、10 skipped。
  完整套件目前在該檔收集階段失敗，原因是既有 bridge 匯入目前
  `ada_grasp_ctrl.ros_execution.bridge` 未提供的 `ACTION`；本次未修改該問題。
- 新增 Python 檔案 Ruff、編譯檢查與 `git diff --check` 通過。

測試紀錄與程式檔案雜湊存於
`/home/hao-fang/hugs-workspace/outputs/dual_camera_calibration_validation_20261127`。
ROS 測試 JSON 的 `rejected` 欄位值為 service 回覆的 `success`，因此 `false`
表示該失敗情境被正確拒收。

### 手腕模式 Trigger／Save 驗證（2026-11-27）

- 單相機及雙相機校正測試：41 passed；雙相機案例同時覆蓋 static／wrist。
- 已安裝官方 collector 的 ROS 測試：wrist 與 static 各成功保存並輸出 2 筆配對。
  檢查每側影像時間、PNG 像素、pose 內容、export 及求解模式 metadata。
- wrist 模式另驗證只有左手 TF 時拒收，補齊右手 TF 後可正常採集；
  單邊存檔失敗與其他缺影像／過期等情境也正確拒收並可恢復。
- 已安裝 wrist headless launch：左右末端設定正確，服務可用、缺圖拒收、正常關閉。
- Ruff、Python 編譯及 `git diff --check` 通過；套件重新建置完成。

本輪只跑上述相關測試，未重跑完整套件。測試使用合成影像與 TF，未啟動真實硬體，
未執行實體外參求解或 GUI 點擊驗收。
資料與紀錄：`/home/hao-fang/hugs-workspace/outputs/wrist_camera_capture_validation_20261127`。
