# Isaac Sim 单目 / OpenVINS 已完成验证

Ubuntu 22.04，OpenCV 4.5.4，Ceres 2.0，Eigen 3.4，OpenVINS ROS-free，编译目录 /home/starry/isaac_openvins/build。
源代码来自 rpng/open_vins 官方仓库 master 的下载快照，另添加 run_isaac_mono.cpp 数据读取入口。

输入 D:\IssacProjects\Outputs\openvins_full_20261031：63秒、1261张752×480单目灰度图、12601条200Hz IMU与真值。开头保留3秒悬停。
使用真实渲染图像和加噪合成IMU。静止初始化开启，try_zupt=true，zupt_only_at_beginning=true，init_imu_thresh=0.1。固定已知标定，关闭在线内外参和时间偏移优化。没有使用真值初始化或辅助估计。

结果：成功退出，1209个估计位姿，覆盖2.6至63秒。位姿数值有限、时间戳严格递增、四元数单位长度检查通过。
与200Hz位置真值按时间匹配并做全轨迹SE(3)刚体对齐，尺度固定1：位置RMSE 0.836055m，最大2.227540m，末端0.606700m。仅评估位置，未报告姿态误差。对齐后的误差不代表绝对地理定位误差。

输入的IMU由USD轨迹差分并加噪得到；这次验证的是合成环境中离线单目VIO数据链路。尚未实现Isaac Sim播放时向OpenVINS实时推送传感器数据。

再次运行：双击 D:\IssacProjects\IsaacSim_OpenVINS_基础环境\run_openvins.bat。
默认读取上述已验证序列，会覆盖 D:\IssacProjects\Outputs\openvins_result_20261031\estimate.tum。输入目录可编辑bat中的 /mnt/d/... 数据路径；更改分辨率/焦距/安装位姿/噪声时同时更新 openvins_mono_config。

estimate.tum 为仿真相对时间秒、位置xyz、四元数xyzw；坐标系为估计器局部参考系，未做真值对齐。aligned_positions.csv 为对齐后坐标与真值和位置误差，evaluation.json 保存本次评估。再次运行后需要重新评估，原图表不会自动更新。

运行日志：本聊天工作目录 work/openvins_estimator.log。
官方依据：https://docs.openvins.com/gs-installing-free.html
