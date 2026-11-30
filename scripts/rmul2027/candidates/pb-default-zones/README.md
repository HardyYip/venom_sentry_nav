# 北极熊默认 RMUL 行为树的中央区导航仿真候选

本候选取项目锁定的北极熊 pb2025_sentry_behavior 版本 d111b635d326775c6c19aa12500a0bbd6a27a588。仿真入口从原 params/sentry_behavior.yaml 读取客户端 target_tree 和服务端的 5 Hz 频率，在 BehaviorTree.CPP 4.6.2 中执行 rmul_2025。与上游 XML 的逐字节对比只允许一处编辑，即正常导航分支 PubNav2Goal 的坐标从 (4.65, -3.50, 0) 更新为当前场地中央区中心 (4.80, -3.00, 0)。按当前地图坐标，两个点均位于 3 米见方的中央区内。旧点与区中心相距约 0.522 米。

## 输入与输出

- native-nav/pb/sim_tree.cpp 为隔离 CAD 小车提供叶节点绑定。比赛阶段、剩余时间来自 2027 模拟裁判报文。IsStatusOK 在本夹具中取本车里程计时效和传感器就绪状态，夹具没有补给区信号，旋转和直接速度叶节点只返回状态。未启动上游 ROS 决策服务、加载上游完整插件或连接实体裁判。
- 行为树给出地图目标，control_zone.py 按图校验区域和净空、换算 Nav2 本地坐标并去重下发。导航端 navigation.json 只有起点、雷达外参与车身轮廓。红高地、蓝高地两个夹具在评分端保留各自的请求用于排查目标泄漏，正常分支仍由默认树选中央。
- 模拟裁判断流、比赛结束或树目标变化会取消在途目标。区内到点停稳后，通过新 RFID 和场地区域状态联合确认。该确认和取消保护在仿真导航适配器中执行。
- 当前只验证正常中央区导航链。补给点 (0, 0) 仍是原树数据，位于本仿真批准的控制区之外。真实机器人状态、补给逻辑、底盘旋转执行和上游 ROS 插件端到端运行均未验收。

## 复验

在 native-nav 运行 `python3 -u run-tests.py 新目录名`，将新目录名换成尚不存在的英文字母、数字或连字符组合。首次六场正式结果在 pb-qualification-01/summary.json，重新运行后，新结果目录还会生成逐场 trace.jsonl。pb/check-default.py 接受锁定版本上游源码的 tar.gz 路径，检查默认配置与 XML 改动，并用原树和修改后的树各运行五组输入。比对结果在 pb-qualification-01/default-comparison.json。

仿真所需的 pb/sim_tree 和同目录通用库使用项目所锁定 BehaviorTree.CPP 提交 2a8a226fbbd99f524f0796e0d8a3145773c61c06 构建。使用该库的 include 和 lib 路径编译 pb/sim_tree.cpp（C++17），链接 -lbehaviortree_cpp，并设置相对库搜索路径 $ORIGIN。


## GitHub 候选的运行依赖

在 native-nav 下执行 `bash pb/build.sh /path/to/behaviortree-install` 可从源码构建仿真行为树程序。单独核对树时，运行 `python3 pb/check-default.py /path/to/upstream-source.tar.gz`。

完整 Gazebo 复跑使用此前 CAD 仿真环境。运行 run-tests.py 前，将 ODIN_RUNTIME 指向包含 root、omni、pb_nav2_plugins、field-models 和 gfx 的已有运行环境，NAV_BASELINE 指向包含 planner-install 的既有基线，NAV_FIXTURE_ASSETS 指向包含 cad、map、safety-install 的已验收夹具目录。启动脚本按 fixture-assets.sha256 检验输入文件。候选分支提供决策树、源码、测试场景描述和六场摘要，模型、栅格、预编译运行库和逐帧原始记录保存在原仿真工作区。

## 候选决策入口

在本目录运行 `./run_nav.bash` 可由默认 RMUL 树选中央区并完成一场 CAD 仿真。首次运行需设置 BTCPP_PREFIX 或预先执行 pb/build.sh。可将 central-capture、referee-loss、match-finished、rfid-missing 等用例名传给入口。其他导航候选的同名入口加载本包的同一份树和决策程序，同时挂载该分支已验收的 Nav2 参数、双雷达配置和导航节点。贴边分支在树派发目标后才按实际路程设置贴边限速。每轮输出目录内可核对 candidate-profile.json、navigation.json 和 trace.jsonl。

共用包的维护分支为 `sim/pb-default-zones-candidate-20261130`。发布时将这个目录的同一 Git 树对象同步到各候选分支，使每个分支都可以按自己的提交复现。分支间的验收摘要见 [五条候选决策复验](profile-qualification.json)。
