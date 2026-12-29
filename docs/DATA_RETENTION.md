# 数据保留与安全清理

更新 2026-12-02。长期保留当前隧道环境及源素材、测试必要的小样本与夹具生成器。40 m S 弯验收原图及可重建产物已清理，环境和小型验收证据仍可使用。

## 当前保留范围

| 内容 | 位置 |
|---|---|
| 当前默认隧道、机器人、光学资产与配套标定 | `local_data/stage_b/contact_demo_buffered/`，约 1.83 GiB，全部运行资源位于包内 |
| 40 m S 弯 GUI 世界与小型记录 | `local_data/stage_b/s_curve_gui_full_20261201_144608/` 中的 `inputs/`、界面配置、性能与验收报告 |
| 40 m S 弯冻结资产与小型记录 | `local_data/stage_b/s_curve_holdout_73164283/` 中的配对配置、标定、最终光学场景及验收报告 |
| 40 m S 弯环境依赖 | 2026-12-01 的环境清单在 `local_data/cleanup_20261201/cleanup_plan.json`。冻结场景还引用 `s_curve_holdout_58472619/optics/` 的光学网格，以及 `s_curve_coverage_preflight/surface/` 的贴图配方。清理前逐项核对这些依赖 |
| 当前环境的官网源素材 | `local_data/stage_b/sources/`，约 0.61 GiB |
| 测试必要的小样本与生成器 | Git 中的 `src/**/test/`、配置和 `assets/cracks/generated/`；常规测试运行时生成夹具，不常驻完整 3 m/20 m 数据 |
| 本轮盘点、验证与清理记录 | `local_data/test_dependency_inventory_20261104/`、`local_data/cleanup_20261104/`；小型清单和日志，不含已删除数据的备份 |

源码、Git、已入库文档/媒体、参考资料及现有 `build/`、`install/` 不在本轮清理范围。

## 2026-12-02 S 弯数据清理

清理 855 个候选路径，包括三批 40 m 原始采集、独立重成像、拼接和开发对照产物，以及已完成测试的临时夹具。
文件系统可用空间实际增加 **359.76 GiB**。1,139 个保留文件的哈希与清理前一致，当前直道及两套 S 弯配置通过世界和光学检查，
全套回归 1,136 条记录零失败、零跳过。保留约 31 MiB 的关键报告、配置与脚本，首次报告的内容和路径保持原样。
清单和检查结果位于 `local_data/cleanup_20261202/`。需要原图时按 [阶段 C](STAGE_C.md#40-米-s-弯重新采集)重新采集，在新目录产生独立记录。

## 2026-12-01 S 弯开发数据清理

清理 23 组旧短程采集、首次中止的全程试采、动力学与性能对照和测试临时文件，释放约 64.63 GiB。40 m 采集与独立重成像各通过 1,008 项会话哈希校验，986 个保留文件的哈希与清理前一致。完整回归汇总 1,095 项，零失败、零跳过。清单和复验记录位于 `local_data/cleanup_20261201/`。路线图的历史命令需要先重新准备该节对应的输入，再写入新的结果目录。

## 2026-11-04 已执行清理

按用户批准的清单删除 66 个顶层目录或文件：`sessions/` 的全部历史会话、`local_data/stage_b/` 中除上述两个保留目录以外的所有旧环境和 11 个压缩包、`local_data/evaluation/`、历史任务配置/日志、RViz 缓存、展示导出与旧盘点文件。文件系统可用空间增加约 **122.20 GiB**；删除前后核验 778 个保留文件的 SHA-256 一致，当前环境包的 378 项文件身份匹配原清单。清理记录为 `local_data/cleanup_20261104/cleanup.json`。本轮没有给删除的数据另建大型归档。

历史 20 m 的原图、独立重成像、整图、综合实验环境及原始验收/评价归档均已删除；Git 文档保留历史实测结论，但不能再用本机原数据逐字节复核。重新采集和拼接会产生新数据、新报告，不恢复旧证据身份。默认包可继续运行，综合场景按 [ERROR_SCENARIOS](ERROR_SCENARIOS.md) 重新生成。

清理前的完整回归通过 1069 个独立用例（983 Python、86 C++），另有 5 个 CTest 入口通过，`colcon` 汇总 1074 条。其中 Python 测试在禁止读取已有 `sessions/`、`local_data/` 数据的检查下通过；测试夹具自行生成。`tools/integration/` 中 D1/D2/D3 的参数化复现脚本需要在运行前临时准备源数据及参考结果，使用后按需清理，不永久保留完整采集作为测试输入。

清理后再次完整回归，1069 个独立用例与 5 个 CTest 入口全部通过（`colcon` 汇总 1074 条），零失败/跳过，耗时 37.29 s；当前环境光学校准与官网源素材离线校验通过。两轮验证新生成的临时夹具已清理，只保留测试摘要、XML 和日志，位于 `local_data/cleanup_20261104/post_cleanup_tests/`。

## 历史记录

以下保留 2026-10-05 至 2026-10-07 的原保留决策和清理记录；其中“保留/必须保留”仅表示当时状态，不再限制上述用户批准的清理。完整历史目录账本、已删数组、迁移和旧报告覆盖失误在 [整理前快照](history/DATA_RETENTION_SNAPSHOT_2026-10-05.md) 与 [早期清理记录](history/DATA_RETENTION_SNAPSHOT_2026-10-03.md)。历史路径不表示文件现仍存在。

## 1. 历史20米证据位置

| 内容 | 本机位置与依赖 |
|---|---|
| 联合 GUI 原始采集 | `sessions/milestone20_gui_seed20270119_20261005/`，实际会话在其 `sessions/20261005_165603_2cd2422f/` |
| 实际独立重成像 | 同一 GUI 根目录的 `wall_replay/`，不是新建硬链接冒充重渲染 |
| 公开 D1/D2/D3 和完整优化图 | `sessions/milestone20_holdout_seed20270119_20261005/`；capture/reimage 引用上述实际目录，必须保留目标 |
| 冻结协议、真实网格和专项评价 | 同名 `local_data/evaluation/`，含首次记录、`defects_verified/`、`rings_verified/` 与 `evidence_summary.json` |
| 综合生成包 | `local_data/stage_b/milestone20_seed20270119_bundle/`；仅生成端，含真值/密钥 |
| 公开对比页与媒体导出 | `sessions/milestone20_review3_aligned_20261005/`、`local_data/readme_export_milestone20_aligned_20261005/` |
| 名义默认运行包 | `local_data/stage_b/contact_demo_buffered/`；与综合验收包不同 |
| 官网原图、配方和视频来源 | `local_data/stage_b/sources/`、Git 素材清单、`local_data/readme_media_20261002/` |

历史正式会话和反例是否完整以快照及各次 `cleanup.json` 为准；开发归档一般只有报告、配置、日志和小型诊断，不承诺可以原会话重放。D1 不保存浮点原始列缓存，仍依赖 `native_source.json` 中的原图；已有展开结果不是删原图的理由。

## 2. 最近一次清理的边界

20 m 收尾记录已在 `local_data/evaluation/milestone20_holdout_seed20270119_20261005/retained_records/development_preparation_tests_v2.tar.gz` 集中归档，8422 条记录回读哈希核对；清单为 `cleanup.json` / `archive_hashes.json`。删除仅限本轮准备目录、重复/失败展示、开发数组和已完成测试临时目录。

逻辑文件量约 12.63 GiB，按唯一 inode 估算实际约 2.43 GiB，不能按硬链接目录重复相加宣称释放更多空间。正式原图、独立重成像、最终全图及综合包完整保留；首次失败和首次评价不覆盖。

### 2026-10-06 清理

先用 `tools/inventory_data.py` 只读盘点（按 inode 计占用；引用检查覆盖仓库所有被跟踪文本、`local_data/evaluation` 记录和符号链接；只按目录名匹配到的逐条人工核对），再由用户按类别批准。删除 72 个开发期会话及导出目录，释放 283.1 GB。删除前归档了 6936 个小记录（报告、配置、日志、provenance、小预览），每个都回读比对 SHA-256；原图块、大数组和每会话重复的 `optical_assets.json` 未归档，它们的哈希仍保存在已归档的会话清单中。记录见 `local_data/evaluation/cleanup_20261006/`（`cleanup.json`、`archive_hashes.json`、`retained_records.tar.gz`），盘点见 `local_data/inventory_2026-10-06_v2.json`。

属于可删类别但保留的有：`sessions/scale20_holdout_seed20261201_20261005`、`sessions/d3_perf_fused_20261005`（里程碑专项诊断的输入）、`sessions/seam_fusion_holdout_seed20270107_20261005`（[SEAM_FUSION](SEAM_FUSION.md) 声明保留）、`local_data/rviz_preview`（任务管理器的运行时缓存）、`local_data/patent_review`（人工笔记）。清理后，在 `milestone-20m-code` 检出中复核里程碑协议，19 项全部通过（`protocol_verification_after_cleanup_20261006.json`）。被删会话对应的历史评价记录仍保留，但无法再用原数据重跑。

### 2026-10-07 压缩

经用户批准，`local_data/stage_b/` 中上游会话已在 10-06 删除的 11 个生成包（`mount_dev_20261004`、`mount_seed20261103`、`mount_combined_seed20261103`、`boundary_seed202610{23,27,29,31}_bundle`、`wheel81_seed20261009_bundle`、`relief81_seed202610{13,17}_bundle`、`compound81_noise_seed20261117`）打包为同目录 `<名称>.tar.zst`（zstd -10），约 23.9 GiB 降至 7.4 GiB；每个成员从归档回读并与打包前 sha256 比对一致后才删除原目录。使用前须解压：`tar -I zstd -C local_data/stage_b -xf local_data/stage_b/<名称>.tar.zst`，解压结果逐字节相同。另删除 `log/` 下除 `latest*` 指向外的全部 colcon 日志与 `parallel_tests_*` 临时目录（约 5.4 GiB）。逐成员哈希清单见 `local_data/evaluation/compression_20261007/records.jsonl`；复跑盘点分类不变。

## 3. 清理规则

1. 查运行与评价依赖、进程占用、符号链接目标和硬链接，再判断是否可删除。不能仅依据目录命名像中间产物就清理。
   盘点包含 `sessions/`、`local_data/` 根目录的符号链接（包括断链），只统计链接自身，不重复遍历目标；被必保入口依赖的中间链接和最终目标一起保留。`exclusive_bytes` 仅计全部 `st_nlink` 链接都在该目录内被观察到的 inode；跨目录及未观察到的链接计入 `shared_bytes`，不保证可释放。盘点仍需人工确认，不能代替文件系统快照或实际删除后的空间测量。
2. 运行、重建和验证期间保留所需原图/元数据，保护首次结果不被覆盖；任务结束后由用户决定保留范围。长期保留当前环境及源素材、测试小样本/生成器，不要求历史正式原图、协议、评价数组或实验环境永久留存。
3. 删除前核验保留项并记录删除范围、可再生成方式及实际空间。可以只保存小型清理/测试摘要，不额外为已批准删除的大数据制作归档；已删除的首次报告不可用新报告伪造。
4. 独立重成像先实际渲染、校验，再决定是否去重；硬链接的再次比较不能作为新的独立证据。共享资产不可原位写入。
5. WSL 工作数据放 Linux 文件系统，优先顺序大块 I/O 与少量压缩归档；不按行/窗口生成海量文件，不在 GUI 定时递归哈希。

目前没有自动按时间或容量删除正式任务的策略；`sessions/mission/` 与 `local_data/mission_runs/` 会累积，按需盘点后手动清理。每个任务所需空间随长度、门控/超扫和输出种类变化，不能把旧 3 m 或 20 m 数字当作硬性上限。

## 4. 搬迁与复查

保留文件哈希与明确迁移映射，使用新的 `--session`、`--unroll`、`--trajectory` 和 `--raw`；历史报告不改路径或首次结果。支持 `holdout_protocol audit-public --relocation` 绑定迁移后的相同产物；通过只证明身份，不代表新的采集或几何验收。

旧反例因清理已不完整时，必须明确标为历史记录，不能在 README 用不存在的会话作快速运行前提。首次部署按 [ASSETS](ASSETS.md) 从网站重新生成。
