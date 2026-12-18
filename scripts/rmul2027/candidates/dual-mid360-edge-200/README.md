# 双 MID360 · 2.00 m/s · Gazebo 候选

基于默认版本 `3eb64d3` 的已展开 C072 Gazebo 工作区，恢复大 yaw 上的两台 MID360。主雷达承担定位、地形和几何障碍观测，辅助雷达使用独立障碍层。保留原启动器兼容名称。未部署真机。

## 范围与结果

- `dual-mid.patch` 包含模型、传感器、视野、健康检查与验收程序的 8 个文件改动。相对已展开的仿真工作区生成，仓库根目录不能直接应用。安装数据见 `cad_mid360_mounts.json`。
- `params.yaml.in` 为最新调参版。前向裁剪 4.0 m，两层膨胀半径均为 0.9 m，代价衰减系数 2.6。只将两处本机行为树路径替换为模板变量。
- 调整前标准轮固定 12/12，迎面 1/3。另测连续七段峰速 1.9991 m/s，见 `long-before.json`。
- 调整后仅做迎面专项 3/3，最近间距 9.74、24.79、8.58 cm，零接触，一次导航重启。见 `headon.json`。目标段中心至障碍 0.85–0.95 m 且真值速度至少 0.03 m/s 的样本累计 1.08 s，时间加权均速 0.899 m/s。尚未完成改后 15 场全轮。

## 复测

需要本地已有的 Ubuntu 22.04、ROS 2 Humble、Gazebo、GPU 和 3eb64d3 已展开环境，包含 CAD 资产、C072 编译安装目录、测试场景和本地 DDS 配置。本目录只提供增量及回执。请使用独立副本，准备脚本会修改该副本源码、参数与运行入口。目录布局为同级的 workspace 和 suite，suite 需带有 planner-install、gicp-install、source，且未包含旧验收回执。

```bash
bash prepare.bash /path/to/copy/suite
export RMUL_ROUND_ROOT="$(mktemp -d)"
bash /path/to/copy/suite/run-standard-round.bash
```

仅做一次迎面诊断可改用 `bash /path/to/copy/suite/run-suite.bash moving-diagnostic-1`。请使用全新的输出目录。保留 WSL 的 /mnt/d 磁盘保护和本机 ROS 域隔离。提交的重定位脚本只做了离线核对。
