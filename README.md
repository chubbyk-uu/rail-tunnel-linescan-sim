# Rail Tunnel Linescan Sim（地铁隧道轨道巡检机器人仿真）

<p align="center">
  <strong>简体中文</strong> | <a href="README.en.md">English</a>
</p>

<p align="center">
  <a href="https://github.com/chubbyk-uu/rail-tunnel-linescan-sim/actions/workflows/ci.yml"><img src="https://github.com/chubbyk-uu/rail-tunnel-linescan-sim/actions/workflows/ci.yml/badge.svg" alt="CI"></a>
  <a href="LICENSE"><img src="https://img.shields.io/badge/License-GPLv3-blue.svg" alt="License: GPL v3"></a>
  <a href="https://docs.ros.org/en/jazzy/"><img src="https://img.shields.io/badge/ROS%202-Jazzy-22314E.svg" alt="ROS 2 Jazzy"></a>
  <a href="https://gazebosim.org/docs/harmonic/"><img src="https://img.shields.io/badge/Gazebo-Harmonic-F58113.svg" alt="Gazebo Harmonic"></a>
  <a href="docs/DEPLOYMENT.md"><img src="https://img.shields.io/badge/CUDA%2012.8%20%7C%20OptiX-9.1-76B900.svg" alt="CUDA 12.8 | OptiX 9.1"></a>
</p>

面向地铁隧道轨道巡检机器人的高保真端到端仿真与重建平台。约 120 kg 轨道车沿钢轨行驶，4096 像素线阵相机与 COB 条形光源共轴连续旋转，编码器逐行触发螺旋扫描；**Gazebo Harmonic** 负责轮轨接触与车体动力学，**NVIDIA OptiX** 负责 GPU 线阵射线成像，**ROS 2 Jazzy / RViz** 提供任务控制。采集的原始图像经标定校正、展开、特征匹配与全局优化，可完整复原 **20 m 直道**与 **40 m S 弯**的百亿像素级隧道内壁展开图。

> **真值严格隔离**：生产重建流水线仅读取原始图像、公开编码器与门控记录、名义配置及标靶估计标定；仿真位姿、真实轮径、安装偏差、隧道网格与缺陷真值仅用于场景生成和隔离评价。

---

## 运行效果

| Gazebo 轮轨行驶与连续旋转扫描 | RViz 任务控制面板与实时预览 |
| :---: | :---: |
| ![Gazebo 旋转扫描](docs/media/gazebo_scan.gif)<br>[查看高清静态图](docs/media/gazebo.png) | ![RViz 采集与控制](docs/media/rviz_capture.gif)<br>[查看高清静态图](docs/media/rviz.png) |

> [!NOTE]
> 以上动图由真实任务的视频生成，用于展示界面与机构运动；采用旧光照配置，不作为当前响应增益 2.4 下的画质或性能证据，详见[媒体来源与哈希](docs/media/README.md)。

---

## 拼接效果

下面两组对照采用同一版式：左列按每圈固定摆放原始条带（保留螺旋倾斜），右列为经标定校正、展开与全局优化后的未融合全图（默认关闭视觉融合）。每组依次展示 **8–11 m 顶部 60°** 概览，以及环缝与细裂缝的 **1:1 原尺度局部（0.2 mm/px）**；横向为沿隧道中心线里程，纵向为截面弧长。

### 20 米直道（综合误差场景）

![20 米直道原始螺旋条带与优化全图，含板缝和裂缝局部](docs/media/reconstruction_comparison.png)

取自 20 m 直道综合误差验收数据（同时叠加轮径偏差、扫描轴安装误差、轨道起伏与假设噪声）。[图片来源](docs/media/README.md#20米里程碑对比2026-10-05)

### 40 米 S 弯（名义弯道场景）

![40 米 S 弯原始螺旋条带与优化拼接对照，含环缝和裂缝原尺度局部](docs/media/s_curve_40m_comparison.png)

取自 40 m S 弯左弯段（最小中心线半径 30 m，完整成图覆盖 0–40 m × 上方 240°）。[查看 S 弯全长概览](docs/media/s_curve_40m_mosaic.png) · [图片来源](docs/media/README.md#40-米-s-弯拼接2026-12-02)

---

## 验收结果

| 场景 | 窗口内 / 窗口间接缝 P95 | 全图规模与覆盖 | 关键性能指标 |
| :--- | :---: | :---: | :--- |
| [20 米直道综合误差](docs/MILESTONE_20M.md) | **0.515 / 0.587 px** | **57.60 亿像素**，零空洞 | 含轮径、安装、轨道起伏与噪声综合误差 |
| [40 米 S 弯名义场景](docs/MILESTONE_S_CURVE_40M.md) | **0.325 / 0.345 px** | **115.19 亿像素**，零空洞 | 全长成图 **14 分 09 秒**；带贴图 GUI 成像实时率 **0.978**，预览中位数 **30 FPS** |

- 直道综合场景同时开启轮径偏差、扫描轴安装误差、轨道起伏及假设噪声；S 弯使用名义轨道、配对标定与独立裂缝种子，由双测量轮估计车体朝向。
- 口径定义与复现步骤见 [验收协议](docs/EVALUATION.md) 与 [40 米冻结验收复现](docs/STAGE_D.md#40-米冻结验收复现)。

---

## 核心特性

- **轮轨接触动力学与螺旋扫描机构**：120 kg 级前驱轨道车与双 80 mm 测量轮在 Gazebo 中参与真实轮轨接触与导向约束，轨道起伏自然诱发车体横滚、俯仰与升沉。
- **因果编码器时序与 GPU OptiX 成像**：按真实轴角量化边沿经倍分频与门控生成约 28.444 kHz 行触发；OptiX 逐曝光时刻追踪高清管片、砂浆板缝与 0.2–0.6 mm 细裂缝，支持有界缓冲与大块顺序落盘。
- **百亿像素级直道／弯道全局重建（D1–D3）**：融合标靶暗场／平场／畸变校正、CUDA 展开与反采样、图像特征匹配、连续姿态轨迹与共享径向深度联合优化，输出未融合 0.2 mm/px 全图、覆盖次数与来源掩码。
- **可复现的误差场景与真值隔离审计**：提供轮径偏差、固定安装误差、轨道起伏与传感器噪声组合场景，并内置公开输入白名单审计与独立真实网格评价。

---

## 系统架构与工作区

```mermaid
flowchart LR
  subgraph Sim["在线仿真与采集生成（含私有真值）"]
    direction TB
    Cfg["生成配置与私有真值<br/>轨道 / 网格 / 缺陷 / 光学密钥"]
    Gz["ssb_gazebo<br/>轮轨动力学 / 接触 / GUI"]
    Core["ssb_core<br/>编码器时序 / OptiX 成像 / 存储"]
    Rviz["ssb_rviz<br/>任务控制面板 / 实时预览"]

    Cfg --> Gz & Core
    Gz --> Core
    Rviz <--> Core
  end

  Pub[("公开采集会话<br/>原图 / 编码器 / 门控 / 名义配置")]

  subgraph Recon["离线生产重建（严格禁止读取真值）"]
    direction LR
    D1["D1 标定校正与展开"]
    D2["D2 图像特征匹配"]
    D3["D3 轨迹与共享深度优化"]
    Out[("未融合 0.2 mm/px 全图<br/>覆盖次数与来源掩码")]

    D1 --> D2 --> D3 --> Out
  end

  Eval["隔离真值评价<br/>接缝 P95 / 漂移 / 覆盖审计"]

  Core --> Pub --> D1
  Out --> Eval
  Cfg -.仅用于独立评价.-> Eval
```

| 功能包 | 职责说明 |
| :--- | :--- |
| `src/ssb_core` | C++ / CUDA / OptiX 核心：编码器因果时序、OptiX 线阵渲染、会话块存储与哈希溯源 |
| `src/ssb_gazebo` | Gazebo 轨道车动力学世界、轮轨接触、系统插件与扫描光源 GUI |
| `src/ssb_rviz` | RViz 场景可视化插件与 **Tunnel Scan Mission** 任务控制及低频预览面板 |
| `src/ssb_tools` | Python 资产生成、标靶标定、D1–D3 离线重建（CUDA/CPU）与隔离评价工具链 |

> 资产包、原始采集会话、编译产物与运行日志均位于 `local_data/`、`sessions/`、`build/` 与 `log/`，不提交到 Git。

---

## 扫描规格

| 项目 | 当前基线 |
| :--- | :--- |
| 隧道与输出网格 | 截面半径 2.75 m；直道有效 20 m（57,596×100,000 px），S 弯有效 40 m（57,596×200,000 px）；输出上方 240°、0.2 mm/px |
| 相机与扫描门控 | Mono8、4096 像素、7.04 µm 像元、90 mm 镜头；初始朝下，−125°～+125° 采集（250°），固定输出 −120°～+120° |
| 运动与行触发 | 名义 0.2 m/s，**编码器估计** 0.6 m/圈；2500 PPR、AB 四边沿、×128÷15，名义约 28.444 kHz |
| 光学与壁面资产 | 响应增益 2.4、8 µs 曝光、+0.6% 假设畸变；Concrete034、砂浆板缝与多尺度细裂缝 |
| 默认演示配置 | 80/80 mm 测量轮、名义装配、2 mm 档轨道起伏；默认关闭噪声与接缝融合（详见[误差场景](docs/ERROR_SCENARIOS.md)） |

---

## 安装与快速运行

### 运行环境

- **公共基线**：Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic、CUDA Toolkit 12.8、OptiX SDK 9.1.0、系统 Python 3.12。

| 平台 | 部署指南与说明 |
| :--- | :--- |
| **WSL2 / WSLg** | [WSL 安装指南](docs/deployment/WSL.md)：Windows NVIDIA 驱动、隔离 OptiX 运行库与私有 Mesa；仓库与数据放 Linux 文件系统 |
| **原生 Ubuntu** | [原生 Linux 安装指南](docs/deployment/LINUX.md)：系统 NVIDIA / OpenGL / OptiX，不加载 WSL 组件 |

> [!IMPORTANT]
> 完整验收在 **WSL2 / RTX 5080** 上完成；原生 Linux 尚未在另一台独立主机完成全套验收。请先按 [公共部署指南](docs/DEPLOYMENT.md) 完成依赖安装、构建与真实 OptiX 射线自检，再生成场景资产。

### 资产准备与启动任务

公开纹理源（[Concrete034](https://ambientcg.com/view?id=Concrete034) 等 CC0 素材）通过脚本自动下载并校验 SHA-256，随后在本机生成完整 20 m 默认演示包（生成器拒绝覆盖已有目录；如已有现成演示包可直接跳至第 3 步）：

```bash
# 在仓库根目录执行，并已 source /opt/ros/jazzy/setup.bash 与 install/setup.bash
# 1. 下载并校验公开 PBR 源素材（自动继承终端代理配置）
python3 tools/download_demo_sources.py --output local_data/stage_b/sources \
  > /tmp/ssb_download.log 2>&1

# 2. 从源码与原图生成默认 20 m 演示包（原生 Linux 将 --runtime wsl 改为 --runtime native）
python3 tools/build_demo_from_sources.py --runtime wsl \
  --sources local_data/stage_b/sources --work local_data/stage_b/build_NEW \
  --output local_data/stage_b/contact_demo_buffered > /tmp/ssb_assets.log 2>&1

# 3. 启动 Gazebo + RViz 任务界面（在 RViz 面板点击 Start 开始采集）
tools/run_mission.sh --gz-gui > /tmp/ssb_mission.log 2>&1
```

- **任务模式说明**：RViz 中 **Wall coverage** 用于指定目标壁面起点与长度（最短 1 m，支持 Start / Pause / Resume / Stop），车辆会自动初始化到派生的超扫起点；**Vehicle travel** 仅指定车体估计行程，不能直接等同于同长度完整壁面覆盖。
- 采集阶段保存原始 Mono8 图像，畸变与平场校正统一在离线拼接前执行。提交或源码更新后（包含文档提交）采集前需完整重建以保证构建溯源一致。
- 无界面采集、离线重建（D1–D3）、结果浏览与手动下载说明见 [快速运行](docs/QUICKSTART.md) 与 [素材与生成](docs/ASSETS.md)。

---

## 测试与验证

```bash
# GPU 主机全套测试（合入 main 前门禁：含 OptiX / CUDA，零跳过）
python3 tools/run_tests.py > /tmp/ssb_test.log 2>&1

# 仅检查当前分支改动行代码风格（ruff + clang-format）
python3 tools/lint_changed.py
```

- GitHub Actions CI（[.github/workflows/ci.yml](.github/workflows/ci.yml)）在无 GPU 容器内执行 `-DSSB_IMAGING=OFF` 的 CPU 构建与 `--profile cpu-ci` 回归，不能替代 GPU 主机全套测试。
- 常规自动测试会自行在临时目录生成小样本；真实规模采集、独立重成像及几何验收请从 [集成工具](tools/integration/README.md) 运行。

---

## 文档导航

| 入口 | 内容概览 |
| :--- | :--- |
| [文档总索引](docs/README.md) / [系统设计规范](DESIGN.md) | 现行交付范围、真值边界、分章设计与各阶段操作 |
| [公共部署](docs/DEPLOYMENT.md) / [快速运行](docs/QUICKSTART.md) / [素材与生成](docs/ASSETS.md) | 依赖构建、OptiX 自检、资产生成、无界面采集与重建命令 |
| [20 米直道](docs/MILESTONE_20M.md) / [40 米 S 弯](docs/MILESTONE_S_CURVE_40M.md) / [验收协议](docs/EVALUATION.md) | 实测验收结果、取点规则、真值隔离与证据边界 |
| [误差场景](docs/ERROR_SCENARIOS.md) / [阶段 D 操作](docs/STAGE_D.md) / [性能分析](docs/D3_PERFORMANCE.md) | 误差注入与复现命令、40 m S 弯冻结复现及各阶段耗时 |
| [后续计划](docs/ROADMAP.md) / [数据保留策略](docs/DATA_RETENTION.md) | 50 m 扩展规划、本地大数据保留范围与安全清理 |
| [开发守则](docs/DEVELOPMENT_RULES.md) / [历史归档](docs/history/README.md) | 证据链、构建溯源、WSL I/O 约束与历史失败记录 |

---

## 开源许可

本项目源码与随仓库发布的生成素材（`assets/cracks/generated/`）采用 **GNU General Public License v3.0 or later (GPL-3.0-or-later)** 许可协议发布，详见 [LICENSE](LICENSE)。

> 说明：演示场景依赖的公开 PBR 纹理原图（ambientCG `Concrete034`、Poly Haven `Painted Plaster Wall` / `Grey Plaster`）采用 **CC0** 许可，由使用者通过下载脚本在本地获取，不随本仓库分发。
