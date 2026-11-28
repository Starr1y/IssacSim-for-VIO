# Isaac Sim 双目无人机导航仿真

在 Isaac Sim 6.2 中模拟无人机起降、航点飞行和带风悬停。OpenVINS 使用 20 Hz 双目图像和 200 Hz IMU 估计轨迹。RViz 显示估计、仿真真值及视觉特征。

## 启动

1. 克隆到任意 Windows 本地目录。在线模式需要 Isaac Sim 6.2、WSL Ubuntu 22.04 和 ROS 2 Humble。首次安装按 [开发环境配置](docs/development.md) 构建接收端。
2. 从 PowerShell 运行 `.\start_demo.bat`。选 **1** 打开上位机、Isaac Sim 和 RViz，**2** 手动录制，**3** 固定轨迹采集，**4** 回放最近一次保存的在线会话。
3. 在上位机选择起飞。系统完成静止初始化后执行。

悬停时，上位机显示「视觉锁定」表示双目视觉正在提供横向位置反馈。顶部靶心按钮可把 RViz 的 OpenVINS 显示位置对齐到同一时刻的仿真真值，原始估计仍可从会话的 `estimate.tum` 读取。圆箭头按钮会保存当前采集并开启新会话。

采集按 EuRoC 目录结构写入克隆目录旁边的 `Outputs`。例如原工程仍输出到 `D:\IssacProjects\Outputs`。用 `ISAAC_OUTPUT_ROOT` 可以为个人实验指定其他位置。

## 工程目录

| 位置 | 内容 |
| --- | --- |
| `ground_station/` | 上位机界面、命令和 PID 调参 |
| `manual_control/` | 飞行控制、风扰、IMU 噪声及手动录制 |
| `live_vio/` | 在线双目采集、ROS 接收、OpenVINS 适配和视觉悬停 |
| `openvins_drone_lab.usda`、`scene/` | Isaac Sim 主场景和共享 RViz 场景快照 |
| `capture_config.json`、`openvins_stereo_config/` | 采集和估计器标定 |
| `vio_replay/`、`meeting_scenarios/` | 录制回放和弱纹理对照场景 |

[开发与协作](docs/development.md) · [跨网络部署](docs/network.md) · [PID 调参与模型 API](docs/pid-tuning.md) · [历史资料](docs/archive/)
