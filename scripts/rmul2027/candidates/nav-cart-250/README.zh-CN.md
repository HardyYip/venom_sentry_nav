# 2.50 m/s 独立导航仿真候选

## 默认决策仿真

运行 `./run_nav.bash`，由北极熊默认树在开赛后选择中央区。它加载本候选的 Nav2 参数、双雷达配置和控制链。复跑多个状态可执行 `./run_nav.bash central-capture referee-loss match-finished rfid-missing`。树和裁判输入维护在[共用决策包](../pb-default-zones/README.md)，CAD 地图、运行缓存以及 BTCPP_PREFIX 的准备方式也见该说明。

配置基于正式 2.00 m/s 版 `3eb64d3`。独立 Gazebo 全向底盘沿用正式版 ODIN 安装姿态（参考轴下俯 10°）。控制器和速度平滑器使用 2.50 m/s 平移合速度上限、1.75 m/s² 平面加速度上限。候选参数覆盖项见 [speed.yaml](native-nav/speed.yaml)，实际加载配置的一个样本见 [nav.yaml](native-nav/nav-20261127-112203-117964551/left-far-01/nav.yaml)。

在有用户命名空间、NVIDIA GPU 和 bubblewrap 的原验收机执行 `./run_nav.bash --regression`。复跑前，将已验收的 Jammy/Humble/Fortress 缓存链接到本目录的 runtime（包含 root、omni、pb_nav2_plugins、field-models、gfx），并把完整测试归档链接到 ../c072-verify-headon-planar-accel-20261123。native-nav/safety-install/lib 需要 PoseFresh 插件，可从原验收环境恢复或在同一 Humble 环境中从 native-nav/safety-src 构建。运行缓存、归档和已编译插件需在本机提供，依赖指纹见 [preflight.json](native-nav/preflight.json)。入口创建新目录，执行碰撞检测阳性对照、12 场固定障碍、3 场对向移动障碍、28 米纵向直线、约 28.3 米对角线自主导航和独立速度平滑器台架。到点判据为位置误差小于 0.12 m 并连续至少 1 s 停稳，障碍物净距须大于 0.05 m。

直线导航测量规划器和控制器在空旷路线主动选择的速度。台架给仿真底盘的速度平滑器输入超过上限的斜向请求，从速度命令和 Gazebo 里程计检查限速、持续速度和停车。20 Hz 速度命令相邻样本的平面向量变化上限为 0.0875 m/s。实车加速度和原车完整定位仍待验证。

## 相对正式版的改动

| 参数 | 正式版 | 候选 |
|---|---:|---:|
| 控制器与速度平滑器的平面合速度上限 | 2.00 m/s | 2.50 m/s |
| 平面加速度上限 | 1.75 m/s² | 1.75 m/s² |
| 控制器保留的前方路径长度 | 3.25 m | 4.00 m |
| 全局与局部代价地图的障碍膨胀半径 | 0.70 m | 0.90 m |
| 膨胀层代价衰减系数 | 4.0 | 2.6 |
| 车身轮廓附加宽度 | 0.02 m | 0.02 m |

首次仅提高速度上限的完整冷启动轮固定障碍 12/12、对向障碍 1/3。两个失败场景到移动箱的净距为 0.03789 m 和 0.04515 m，验收门槛为 0.05 m。[首轮记录](native-nav/qualification-01/summary.json)。试用较大车身轮廓余量时，控制器因该参数与物理轮廓不符而拒绝启动。[启动诊断](native-nav/clearance-check-02/headon-01/controller.log)。当前候选把车身轮廓恢复到基线，扩大障碍周围的代价范围，使规划器更早留出空间。三场单独对向复测的实际净距见 [诊断复测](native-nav/clearance-check-03/summary.json)。

## 2026-11-27 正式轮结果

正式冷启动固定障碍 12/12，对向移动障碍 3/3，全部到点停车、零接触。最小固定净距 20.61 cm，对向 8.92 cm，最大到点误差 7.77 cm，连续停稳最短 1.60 s。对角线自主导航里程计峰值 2.4973 m/s，连续 8.8 s 达到或超过 2.48 m/s。28 m 纵向自主导航峰值 2.204 m/s。独立限速台架实测 2.500 m/s 持续 2.78 s；20 Hz 指令最大平面步进 0.0875 m/s，里程计加速段拟合 1.741 m/s²。

[避障审计](native-nav/nav-20261127-112203-117964551/audit.json) · [对角线自主导航](native-nav/nav-20261127-112203-117964551-diagonal/diagonal-audit.json) · [速度台架与纵向导航](native-nav/nav-20261127-112203-117964551-ramp/speed-audit.json)
