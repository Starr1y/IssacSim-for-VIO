# 单目 EuRoC 格式采集

默认配置：单目灰度 PNG（752×480，20 Hz），IMU（200 Hz），同频真值（位置、姿态、速度、陀螺偏置、加速度偏置）。遵循 EuRoC 数据组织和 SI 单位，使用本仿真相机的内外参。没有 cam1，不使用 EuRoC 实物相机的标定数值。

## 直接修改的配置
用记事本编辑同目录 capture_config.json，保存为 UTF-8。

| 配置项 | 默认值及含义 |
|---|---|
| output_root | D:/IssacProjects/Outputs |
| sequence_name | sim_euroc_01；每次换一个名称，已有目录不会覆盖 |
| start_s | 0.0；从轨迹起点开始 |
| duration_s | null；采集到 USD 轨迹结束，或填写例如 30.0 秒 |
| camera.stereo | false；单目 |
| camera.rate_hz | 20；图像每隔 0.05 秒 |
| camera.resolution_wh | [752, 480]；输出宽、高 |
| imu.rate_hz | 200；IMU 每隔 0.005 秒；必须是图像频率的整数倍 |
| imu.noise_enabled | true；加入可复现的白噪声和随机游走偏置，设 false 获取理想基线 |
| imu.seed | 42；噪声随机种子 |
| camera.focal_length_mm | 4.0 |
| camera.horizontal_aperture_mm | 6.4；本模型 fx=fy=宽×焦距/水平孔径，主点位于中心 |

baseline_m 仅用于可选双目模式，单目时忽略。图像无畸变、瞬时曝光（不模拟滚动快门或运动模糊）。改分辨率或光学参数后，采集脚本自动重新写相应内参。

## 运行
在 PowerShell 使用完整路径：
```powershell
& "D:\IssacProjects\IsaacSim_OpenVINS_基础环境\capture_euroc.bat"
```
默认输出 D:\IssacProjects\Outputs\sim_euroc_01。

先试采 5 秒并使用新的目录名：
```powershell
& "D:\IssacProjects\IsaacSim_OpenVINS_基础环境\capture_euroc.bat" --duration 5 --sequence mono_test_01
```

检查已有序列：
```powershell
& "D:\IssacProjects\IsaacSim_OpenVINS_基础环境\validate_euroc.bat" "D:\IssacProjects\Outputs\mono_test_01"
```

launch_environment.bat --check 仍是原来的环境检查入口。正式序列采集使用 capture_euroc.bat。

## 目录与数据内容
```text
sim_euroc_01/
  capture_config_used.json
  manifest.json
  mav0/
    cam0/
      sensor.yaml
      data.csv
      data/<timestamp_ns>.png
    imu0/
      sensor.yaml
      data.csv
    state_groundtruth_estimate0/
      sensor.yaml
      data.csv
  calibration/
    kalibr_imucam_chain.yaml
  extras/
    pose_height.csv
    gt_geodetic.csv
    01_map/
    07_dem/
```

cam0/data.csv：timestamp_ns、filename。
imu0/data.csv：timestamp_ns、gx、gy、gz（rad/s）、ax、ay、az（m/s²）。
state_groundtruth_estimate0/data.csv：timestamp_ns、px/py/pz、qw/qx/qy/qz、vx/vy/vz、bgx/bgy/bgz、bax/bay/baz，共 17 列。
extras/pose_height.csv 是图像时刻对应的 IMU/机体位姿与平地高度；extras/gt_geodetic.csv 同样与图像时刻对齐。

坐标为 ENU 米制世界坐标，Z 向上；四元数为 Hamilton wxyz，表示机体/IMU到世界。相机光学轴 X 向右、Y 向下、Z 向前；T_BS 将传感器坐标变换到机体/IMU坐标。
默认相机到 IMU 外参旋转 diag(1,-1,-1)，平移 [0,0,-0.12] 米。IMU 与机体同坐标系。

统一使用整数纳秒：默认起始值 1700000000000000000，仅为人为设定的合成时间原点，不表示真实采集 UTC。图像时间戳是 IMU 时间戳的严格子集；保存包含区间两端，5 秒为 101 张图和 1001 条 IMU/真值，63 秒为 1261 张图和 12601 条 IMU/真值。

## 仿真方式和适用范围
本采集器采用已有 USD 轨迹离线回放。图像在指定轨迹时刻渲染；IMU 由同一轨迹的有限差分计算角速度和比力 R_WB.T×(a_world−g)，再按配置加入噪声与偏置。IMU 不是从 PhysX IMU 插件读取，不包含飞行动力学、振动和真实传感器效应。manifest.json 明确记录来源。

数值微分使用 IMU 步长。预存轨迹方向为四元数，计算时先连续化符号；比力保留重力项，因此静止时理想加速度为 [0,0,9.81]。若源轨迹本身不平滑，导出的 IMU 也会出现尖峰。
噪声配置参考 OpenVINS 的 EuRoC 配置，仅作为合成噪声近似。噪声开启时，真值 CSV 保存实际注入的时变偏置。

地理坐标通过 WGS84 ENU/ECEF 变换生成，默认原点 (0°,0°,0 m) 为仿真假设。地图与 DEM 从环境目录复制；如手动改变地形或地图相机，需要先重新生成它们。

calibration/kalibr_imucam_chain.yaml 提供当前相机标定。EuRoC 目录结构不等于已经运行 OpenVINS；还需要配置单目估计器或数据回放接口，max_cameras=1、use_stereo=false，并使用此仿真标定。OpenVINS 尚未运行验证。

完成以 manifest.json 的 status=complete 为准。Kit 原有退出返回码问题可能仍使终端返回 1；校验脚本会独立检查实际文件和时间戳。中断或失败的目录应改名保留或手动清理，再用新 sequence_name 运行。

## 参考
- ETH 官方 EuRoC 页面：https://projects.asl.ethz.ch/datasets/euroc-mav/
- OpenVINS EuRoC IMU 配置：https://github.com/rpng/open_vins/blob/master/config/euroc_mav/kalibr_imu_chain.yaml
- OpenVINS 仿真模型：https://docs.openvins.com/simulation.html
