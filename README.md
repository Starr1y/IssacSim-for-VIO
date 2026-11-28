# Isaac Sim 双目无人机导航仿真

使用 Isaac Sim 6.2 模拟无人机起降、航点飞行和带风悬停。双目相机以 20 Hz 采集，IMU 以 200 Hz 采集。OpenVINS 接收双目和 IMU 数据，RViz 显示估计轨迹、仿真真值和视觉特征。

## 启动

1. 在线模式需要 Windows 上的 Isaac Sim 6.2，以及 WSL Ubuntu 22.04 中的 ROS 2 Humble、RViz 和 OpenVINS。接收端的构建入口为 `live_vio/build_receiver.sh`。
2. 当前工程使用 `D:\IssacProjects\IsaacSim_OpenVINS_基础环境` 和 `D:\isaac-sim-standalone-6.2.0`。如果换电脑或目录，先检查启动脚本、采集配置和 WSL 构建脚本中的本机路径。
3. 运行 `start_demo.bat` 并选择 **1**，或直接运行 `start_ground_station.bat`。在上位机发出起飞指令后，系统会先完成静止初始化。

悬停时，上位机显示「视觉锁定」表示双目视觉正在提供横向位置反馈。顶部靶心按钮可把 RViz 的 OpenVINS 显示位置对齐到同一时刻的仿真真值，原始估计仍可从会话的 `estimate.tum` 读取。圆箭头按钮会保存当前采集并开启新会话。

采集默认输出到 `D:\IssacProjects\Outputs`，采用 EuRoC 目录结构。

- [上位机与自主起降](自主起降与上位机使用说明.md)
- [在线模式与跨网络部署](live_vio/在线模式与跨网络部署说明.md)
- [PID 调参与模型 API](PID调参与模型API.md)
