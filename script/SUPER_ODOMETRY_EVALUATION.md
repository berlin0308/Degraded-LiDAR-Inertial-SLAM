# Super Odometry：既有 evaluation 與 block-lidar（MILL19）可用項目

本文件整理 repo 內 Super Odometry **可跑的評估／記錄方式**；block-lidar（MILL19 Velodyne bag）在流程跑通後可直接沿用相同 topic 與腳本。路徑以 repo 根目錄 **`RLM/`**（含 `Cross-Modal-Filtering-SLAM`）為準。

---

## 1. 執行時可訂閱的 ROS 介面

[`super_odometry`](../super_odometry) 在執行時會發佈（`ProjectName` 為空字串時 topic 即下列路徑）：

| 類型 | Topic（常見） | 用途 |
|------|----------------|------|
| 里程計 | `/laser_odometry`（`nav_msgs/Odometry`） | 即時位姿、Rerun／軌跡對齊 |
| 路徑 | `/laser_odom_path`、`/imuodom_path`（`nav_msgs/Path`） | 軌跡序列、benchmark 腳本訂閱 |
| 優化統計 | `/super_odometry_stats`（[`OptimizationStats`](../super_odometry_msgs/msg/OptimizationStats.msg)） | ICP 迭代、延遲、不確定度、點雲配對數量等 |
| 點雲 | `/registered_scan` 等 | 視覺化與定性「地圖是否飄」 |

Block-lidar（MILL19）使用 [`super_odometry/config/vlp_16_mill19_block.yaml`](../super_odometry/config/vlp_16_mill19_block.yaml) 時，上述 pipeline 與官方 Velodyne 流程一致：**只要 ROS2 bag + super_odometry + Velodyne 轉點雲有跑起來**，這些 topic 就存在。

---

## 2. Repo 內已有程式、可對 block-lidar 使用（不需 bag 內建 GT）

以下皆在 [`script/`](.)，不需 bag 內建真值。

### 2.1 即時／離線視覺化（定性）

- [`visualizers/rerun_visualizer.py`](visualizers/rerun_visualizer.py) + [`visualizers/run_rerun_web_viewer.sh`](visualizers/run_rerun_web_viewer.sh) / [`visualizers/run_mill19_rerun_headless.sh`](visualizers/run_mill19_rerun_headless.sh)  
  - 訂閱 `/registered_scan`、`/laser_odometry`、可選相機。  
  - **性質**：看軌跡／點雲疊圖，不產生數值誤差報告。  
- Headless 錄 `.rrd`：設 **`RERUN_SAVE_RRD`**（見 [`visualizers/rerun_vis.py`](visualizers/rerun_vis.py)）；啟動範例 [`start_superloc_cave01_record_rrd_background.sh`](start_superloc_cave01_record_rrd_background.sh)。

### 2.2 優化與內部狀態時間序列（無 GT 的系統健康／退化 proxy）

- [`save_superodom_stats.py`](save_superodom_stats.py)：訂閱 `/super_odometry_stats`，寫 **Rerun `.rrd`**。  
- [`save_superodom_stats_matplotlib.py`](save_superodom_stats_matplotlib.py)：同上，輸出 **matplotlib 圖**到 `./superodom_stats/`。  
  - **涵蓋欄位**（節選）：`latency`、`n_iterations`、`uncertainty_*`、各種 `plane_*` 計數、`total_translation` 等（完整見 [`OptimizationStats.msg`](../super_odometry_msgs/msg/OptimizationStats.msg)）。  
  - **性質**：監看計算量、延遲、不確定度、配準成功比例；**不是**對真值的軌跡誤差。

- [`save_imu_vs_icp.py`](save_imu_vs_icp.py)：用 stats 裡 **`iterations` / `total_translation`** 畫 IMU 預積分 vs ICP 相關圖。  
  - **性質**：看 LiDAR–IMU 優化是否一致；仍無 GT。

### 2.3 雙路徑 + 粗略幾何量（無 GT）

- [`save_benchmark_result.py`](save_benchmark_result.py)  
  - 訂閱 **`/laser_odom_path`**、**`/imuodom_path`**（與 [`laserMapping.cpp`](../super_odometry/src/LaserMapping/laserMapping.cpp)、[`imuPreintegration.cpp`](../super_odometry/src/ImuPreintegration/imuPreintegration.cpp) 發佈名稱一致）。  
  - **輸出**：各路徑的 **Rerun `.rrd`**；**`{laser|imu}_pose_difference_*.txt`**：僅取該 batch 最後一條 Path 的首末 pose，算位移差與歐氏距離，並以 **10 cm** 判斷是否「回到原點」（偏 loop／起終接近的 heuristic，**不是** SLAM 標準 ATE）。  
  - **性質**：LiDAR 軌跡 vs IMU 軌跡離線對照 + 極粗首末距離；仍無 GT。

### 2.4 手動／多終端 benchmark 流程（Velodyne 與 block 同型感測器）

- [`benchmark_velodyne.yaml`](benchmark_velodyne.yaml)（tmuxinator 類流程）：播 bag、複製 `save_benchmark_result.py` 等。  
  - **套用到 MILL19**：流程概念相同（ROS2 bag + super_odometry），路徑改成你的 **MILL19 bag 目錄**；腳本不綁定資料集名稱。

### 2.5 僅播 bag（無評估邏輯）

- [`run_superodom_bag.sh`](run_superodom_bag.sh)  
- Repo 根目錄 [`RLM/scripts/run_mill19_superodom_bag.sh`](../../scripts/run_mill19_superodom_bag.sh)：環境 + **`ros2 bag play`**，不含 metrics。

---

## 3. Block-lidar（MILL19）資料：沒有內建 GT

[`datasets/mill19_block_lidar/ros2_for_superodom/mill19_block_segment0.db3/metadata.yaml`](../../datasets/mill19_block_lidar/ros2_for_superodom/mill19_block_segment0.db3/metadata.yaml) 僅 **IMU / 影像 / VelodyneScan**，**沒有**真值 pose topic。  
因此：**現有程式無法直接算 ATE/RPE 對真值**；若要，需外加軌跡檔並自行發 `nav_msgs/Odometry`/`Path` 或寫對齊腳本（**repo 內無一站式 GT 模組**；外掛 GT + evo／自寫對齊屬後續選做項目）。

---

## 4. 建議 metrics（分兩層）

### 4.1 有 ground truth（或高精度參考軌跡）時

- **ATE**（Absolute Trajectory Error）：全軌跡絕對誤差（需 SE(3) 對齊後再算，常用 Umeyama／手動固定 yaw）。  
- **RPE**（Relative Pose Error）：區段相對位姿誤差（平移 m、旋轉 rad），對漂移較敏感。  
- **（可選）Yaw / scale**：座標系或尺度不一致時單獨報告。  
- **（可選）CPU / 延遲**：與即時性相關；已有 stats 的 **`latency`**。

### 4.2 無 GT（目前 MILL19 bag 現況）時：repo 已覆蓋或可合理補齊的 proxy

| 方向 | 現有支援 |
|------|-----------|
| 計算負載／即時性 | `save_superodom_stats*` → `latency`、`n_iterations`、點雲數量欄位 |
| 退化／不穩定 | `uncertainty_*`、`plane_*` 計數、Rerun 曲線 |
| LiDAR vs IMU 一致性 | `save_imu_vs_icp.py`、`save_benchmark_result.py`（雙 Path） |
| 定性地圖品質 | `rerun_visualizer`、RViz（見 super_odometry readme） |

**缺口（合理下一步，非現成）**：對外掛 GT 做 **時間同步 + SE(3) 對齊 + ATE/RPE**（或接 `evo`），並可選把 GT 畫進 Rerun。

---

## 5. 小結

- **Super Odometry 已有的 evaluation 方法**：主要是 **(1)** `/super_odometry_stats` 的記錄與繪圖、**(2)** `/laser_odom_path` vs `/imuodom_path` 的離線儲存與首末距離 heuristic、**(3)** Rerun 即時看軌跡與點雲；**沒有**內建 **ATE/RPE 對真值**。  
- **Block-lidar 已有 code 可用的**：上述 script **皆可**在 MILL19 流程跑通後使用；若要嚴格「估得好不好」：**ATE + RPE（+ 可選 scale/yaw）**；在 **無 GT** 下則以 **stats + 雙 path + 視覺化** 為主，**無法**取代對真值的定量誤差。
