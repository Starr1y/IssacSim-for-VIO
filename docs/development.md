# 开发与协作

## 本机配置

Windows 安装 Isaac Sim 6.2。若安装位置与默认值不同，在启动前从同一个 PowerShell 设置环境变量。三个变量均可按需设置。

```powershell
$env:ISAAC_SIM_ROOT = 'E:\Apps\isaac-sim-standalone-6.2.0'
$env:ISAAC_OUTPUT_ROOT = 'E:\VioRuns'
$env:ISAAC_WSL_DISTRO = 'Ubuntu-22.04'
.\start_demo.bat
```

默认 Isaac Sim 安装目录为 `D:\isaac-sim-standalone-6.2.0`，WSL 发行版为 `Ubuntu-22.04`。采集配置中的相对 `scene_file` 和 `output_root` 以该配置文件所在目录为基准。命令行环境变量 `ISAAC_OUTPUT_ROOT` 优先于采集配置，建议填写绝对路径。

在 WSL 安装 ROS 2 Humble 后，从 WSL 终端进入该仓库目录并执行以下命令。 [ROS 2 Humble 安装说明](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)

```bash
sudo apt install build-essential cmake git python3-venv python3-numpy python3-pil \
  libeigen3-dev libopencv-dev libceres-dev libboost-all-dev \
  ros-humble-rviz2 ros-humble-ament-cmake ros-humble-tf2-ros
python3 -m venv --system-site-packages "$HOME/.venvs/isaac-vio"
"$HOME/.venvs/isaac-vio/bin/python" -m pip install -r live_vio/requirements.txt
bash live_vio/build_receiver.sh
```

构建脚本在 WSL 用户目录下的 `~/isaac_openvins` 获取固定版本的 OpenVINS 并编译在线和离线适配器。需要使用其他 Python 环境时，在 `live_vio/network_config.local.json` 中设置 `python_executable`。已有 `/opt/isaac-vio-runtime` 的机器会优先沿用它。

个人地址、端口和 WSL 路径同样可放在 `live_vio/network_config.local.json`，只填写需要覆盖的键。个人配置和运行日志由 Git 忽略。自定义采集目录建议放在仓库外。默认一个 WSL 发行版内同一时间运行一个在线会话。

## 提交前检查

每个任务从 `main` 建独立分支，按功能拆分提交后发起 Pull Request。场景、采集参数与标定涉及多个模块时，在同一个 PR 里说明改动范围、验证方式和复现命令。

```powershell
python scripts/check_repository.py
node --check ground_station/station.js
```

GitHub Actions 对 PR 和 `main` 执行这些静态检查及 Shell 语法检查。涉及在线渲染、控制或估计器时，再在本机用菜单 **1** 跑一次起飞、悬停、保存。精度对比取原始 `estimate.tum`，同时记录场景、航线、风扰和 IMU 噪声。

场景改动时，用以下命令从主 USD 更新共享 RViz 快照。每次在线运行会把快照复制到该次会话目录，旧数据回放优先使用会话自己的快照。

```powershell
.\scripts\isaac_python.bat .\vio_replay\export_replay_scene.py
```
