# 地铁隧道轨道巡检机器人仿真

约 120 kg 的轨道车沿钢轨行驶，4096 像素线阵相机与 COB 条光连续旋转，编码器逐行触发螺旋扫描。Gazebo 模拟轮轨接触，OptiX 加速成像，ROS 2 和 RViz 提供任务控制。采集后的原图经标定校正、展开、匹配和全局优化，拼成直道或弯道的隧道内壁图。

## 运行效果

### Gazebo 轨道车与旋转扫描

![Gazebo 旋转扫描](docs/media/gazebo_scan.gif)

[高清静态图](docs/media/gazebo.png)

### RViz 任务控制与原图预览

![RViz 采集与控制](docs/media/rviz_capture.gif)

[高清静态图](docs/media/rviz.png)

动图由真实任务的视频生成，展示历史界面与机构运动；它们采用旧光照配置，不作为当前增益 2.4 的画质或性能证据。[媒体来源与哈希](docs/media/README.md)。

## 拼接效果

两组图采用同一版式。左列是按每圈固定摆放的原始条带，保留螺旋倾斜。右列是标定校正、展开及优化后的成图。每组先看 **8–11 m 顶部 60°** 概览，再看环缝和裂缝的原尺度局部。横向为沿隧道中心线的里程，纵向为截面弧长。

### 20 米直道

![原始螺旋条带与优化全图，含板缝和裂缝局部](docs/media/reconstruction_comparison.png)

取自 20 米直道综合误差验收数据。[图片来源](docs/media/README.md#20米里程碑对比2026-10-05)

### 40 米 S 弯

![40 米 S 弯原始螺旋条带与优化拼接对照，含环缝和裂缝原尺度局部](docs/media/s_curve_40m_comparison.png)

取自 40 米 S 弯左弯段。线路最小中心线半径为 30 m，完整成图覆盖 0–40 m 和上方 240°。
[查看 S 弯全长概览](docs/media/s_curve_40m_mosaic.png) · [图片来源](docs/media/README.md#40-米-s-弯拼接2026-12-02)

## 验收结果

| 场景 | 窗口内 / 窗口间接缝 P95 | 全图覆盖 |
|---|---:|---:|
| [20 米直道综合误差](docs/MILESTONE_20M.md) | **0.515 / 0.587 px** | 57.60 亿像素，零空洞 |
| [40 米 S 弯名义场景](docs/MILESTONE_S_CURVE_40M.md) | **0.325 / 0.345 px** | 115.19 亿像素，零空洞 |

直道综合场景同时开启轮径偏差、扫描轴安装误差、轨道起伏及假设噪声。S 弯使用名义轨道、配对标定和独立裂缝种子，双测量轮用于估计车体朝向。S 弯全长成图用时 **14 分 09 秒**，单独的带贴图 GUI 采集成像实时率为 **0.978**，预览帧率中位数为 **30 FPS**。[验收口径](docs/EVALUATION.md) · [S 弯复现命令](docs/STAGE_D.md#40-米冻结验收复现)

## 扫描规格

| 项目 | 当前设置 |
|---|---|
| 隧道与输出 | 截面半径 2.75 m，直道有效 20 m，S 弯有效 40 m，输出上方 240° |
| 相机与扫描 | Mono8、4096 像素、90 mm；初始朝下，采集 250° |
| 运动与触发 | 名义 0.2 m/s，**编码器估计** 0.6 m/圈；2500 PPR、AB 四边沿、×128÷15，约 28.444 kHz |
| 光学与壁面 | 增益 2.4、8 µs、0.6% 假设畸变；Concrete034、砂浆板缝、细裂缝 |
| 默认演示 | 80/80 mm 测量轮、名义装配、2 mm 档轨道起伏；噪声关闭 |

重建使用原图、公开编码器和门控记录、名义配置及标靶估计结果。仿真位姿、实际轮径和安装真值用于生成及独立评价。融合默认关闭。[误差场景及生成命令](docs/ERROR_SCENARIOS.md)

## 安装与快速运行

公共环境：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、CUDA Toolkit 12.8、OptiX SDK 9.1.0、系统 Python 3.12。

| 系统 | 部署入口 |
|---|---|
| WSL2 / WSLg | [WSL 安装](docs/deployment/WSL.md)：Windows NVIDIA 驱动、隔离 OptiX、私有 Mesa；数据放 Linux 文件系统 |
| 原生 Ubuntu | [Linux 安装与启动](docs/deployment/LINUX.md)：系统 NVIDIA/OpenGL/OptiX；不加载 WSL 组件 |

完整验收来自 WSL / RTX 5080；原生 Linux 尚未在另一台主机完成全套验收。先按 [公共部署](docs/DEPLOYMENT.md) 安装依赖、克隆、构建并通过真实射线自检，再从网站生成资产。

首次部署使用下面的下载与生成命令。本机已保留 `contact_demo_buffered` 和源素材，可跳过前两步，直接运行 `tools/run_mission.sh`；生成器拒绝覆盖已有环境。

```bash
# 仓库根目录，已 source ROS 和 install/setup.bash；下载支持终端代理配置。
python3 tools/download_demo_sources.py --output local_data/stage_b/sources \
  > /tmp/ssb_download.log 2>&1
python3 tools/build_demo_from_sources.py --runtime wsl \
  --sources local_data/stage_b/sources --work local_data/stage_b/build_NEW \
  --output local_data/stage_b/contact_demo_buffered > /tmp/ssb_assets.log 2>&1

# WSL：Gazebo + RViz，点击 Start 才开始任务。
tools/run_mission.sh --gz-gui > /tmp/ssb_mission.log 2>&1
```

首次部署从 [Concrete034](https://ambientcg.com/view?id=Concrete034) 等公开网站下载原图并本机生成，不需要拷贝旧机器资产。手动下载规格与原生生成选项见 [ASSETS](docs/ASSETS.md)。输出目录须为新目录；提交或源码更新后采集前完整构建，包括文档提交。

RViz 用 **Wall coverage** 指定壁面起点/长度，最短 1 米，支持 Start/Pause/Resume/Stop；车辆初始化到派生的超扫起点。**Vehicle travel** 仅指定车体估计行程，不能当作同长度完整壁面。采集保存原图，畸变与平场留到拼接前处理。无界面采集、重建及浏览命令见 [快速运行](docs/QUICKSTART.md)；综合误差使用专门的资产与冻结参数。

## 文档与验证

| 入口 | 内容 |
|---|---|
| [文档索引](docs/README.md) / [设计规范](DESIGN.md) | 当前规范、分章设计与各阶段操作 |
| [直道 20 米](docs/MILESTONE_20M.md) / [S 弯 40 米](docs/MILESTONE_S_CURVE_40M.md) / [验收协议](docs/EVALUATION.md) | 实测结果、取点、真值隔离与证据边界 |
| [误差场景](docs/ERROR_SCENARIOS.md) / [性能](docs/D3_PERFORMANCE.md) | 误差如何加入、如何复现和阶段耗时 |
| [后续计划](docs/ROADMAP.md) / [数据保留](docs/DATA_RETENTION.md) | 50 米前的容量方案、保留与安全清理 |
| [开发守则](docs/DEVELOPMENT_RULES.md) / [历史归档](docs/history/README.md) | 构建溯源、WSL I/O 与旧失败/旧结果 |

合入前在 GPU 主机运行 `python3 tools/run_tests.py > /tmp/ssb_test.log 2>&1`。GitHub CI 执行 CPU 回归。
常规测试自行生成小样本，完整采集、重成像及几何验收从 [集成工具](tools/integration/README.md)运行。

`src/ssb_core` 负责时序/成像/存储，`ssb_gazebo` 负责动力学与 GUI，`ssb_rviz` 负责面板，`ssb_tools` 负责生成、标定和重建。资产、原始会话、构建和日志不进 Git。
