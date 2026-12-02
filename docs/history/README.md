# 历史文档

这里存放阶段性开发记录、旧参数和失败证据。现行入口见 [文档导航](../README.md)，后续事项见 [路线图](../ROADMAP.md)。

## 2026-12-02 S 弯收尾归档

[40 米 S 弯开发记录](S_CURVE_40M_DEVLOG_2026-12-02.md)保留线路选型、滑移根因、欠曝、吞吐对照、采集性能及早期分段试验。正式结果见 [40 米 S 弯里程碑](../MILESTONE_S_CURVE_40M.md)。

2026-11-04 按用户要求清理了历史采集、拼接、评价归档和旧环境包。归档正文保持当时原文，其中“保留”“当前”和文件路径不表示本机现在仍有这些数据；当前环境、测试小样本与清理范围见 [DATA_RETENTION](../DATA_RETENTION.md)。重新采集产生新证据，不能还原已删除的原始报告。

| 文件 | 内容 |
|---|---|
| [DESIGN_v0.8.md](DESIGN_v0.8.md) | 整理前的完整设计文档快照，含 B2 板缝、接触动力学、工作灯、镜头畸变各轮的过程说明 |
| [STAGE_B_DEVLOG.md](STAGE_B_DEVLOG.md) | 阶段 B 按时间顺序的开发记录：B1 Wall 04 样块、2K 背景、早期 GUI、B2 板缝与裂缝、性能优化、接触动力学、工作灯、眩光、畸变标定 |
| [STAGE_B_QUALITY_PLAN.md](STAGE_B_QUALITY_PLAN.md) | 2026-09-29 外观复核后的六项修正计划（B1–B5）及其完成情况 |
| [STAGE_B_TEXTURE_AUDIT.md](STAGE_B_TEXTURE_AUDIT.md) | 背景纹理清晰度调查与选材决定：Wall 04、Concrete030、concrete_wall_009 淘汰原因，Concrete034 接入、重复度控制、裂缝索引优化 |
| [REVIEW_FIXES_2026-10-01.md](REVIEW_FIXES_2026-10-01.md) | 2026-10-01 代码审核的修复记录与验证结果 |

## 2026-10-04 新归档

| 文件 | 内容 |
|---|---|
| [阶段 D 开发记录](STAGE_D_DEVLOG_2026-10-03.md) | D1–D3 实验、历次模型和门限、失败及性能/证据保护复核的完整快照 |
| [阶段 B 快照](STAGE_B_SNAPSHOT_2026-10-03.md) | 旧画质复核、生成链、任务测试与轨道/车轮参数扫描 |
| [数据清理快照](DATA_RETENTION_SNAPSHOT_2026-10-03.md) | 历次清理、去重、报告覆盖失误与保留范围 |
| [已完成的修复计划](REPAIR_PLAN_2026-10-02.md) | 第 0–7 项实现、验证及后续审核修复记录 |
| [2026-10-06 全面审核修复](REPAIR_PLAN_2026-10-06.md) | 协议搬迁复核、D3 入口与 IRLS 报告、运行时入口、CPU CI、lint、文档链接、集成脚本、数据清理 |

2026-10-06 起集成回归脚本 `tools/test_<名称>.py` 移到 `tools/integration/<名称>.py`（例如 `tools/test_distance_stop.py` → `tools/integration/distance_stop.py`）；归档文中的旧路径不改，见 [集成脚本说明](../../tools/integration/README.md)。

现行重建见 [STAGE_D](../STAGE_D.md)，验收见 [EVALUATION](../EVALUATION.md)，待办见 [ROADMAP](../ROADMAP.md)。历史文中的“待完成”和“最新”只针对归档时，不能替代现行文档。

## 数据清理说明

2026-10-01 清理了 `local_data/` 和 `sessions/` 中不再使用的数据（约 152 GB），清单见
`local_data/data_inventory_2026-10-01.tsv`。2026-10-01 归档组引用的会话和资产目录大多已删除，
文中的数字是当时实测结果的记录，原始数据不再保留。需要复核时，按现行代码和资产重新采集；
重新采集不能保证还原已删除旧会话的原始数据。逐字节一致的确定性重放仅适用于
位姿流、资产、成像配置与运行环境均保持相同的情况。

当前原图和成果保留范围以 [DATA_RETENTION](../DATA_RETENTION.md) 为准，不在历史索引重复维护会话列表。

## 2026-10-05 里程碑文档整理

以下快照保存整理前原文，只调整链接并加历史标记；不重写失败、旧门限和首次数据身份。当前结果统一在 [MILESTONE_20M](../MILESTONE_20M.md)。

| 快照 | 用途 |
|---|---|
| [DESIGN](DESIGN_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [DATA_RETENTION](DATA_RETENTION_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [EVALUATION](EVALUATION_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [D3_PERFORMANCE](D3_PERFORMANCE_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [STAGE_B](STAGE_B_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [STAGE_C](STAGE_C_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [STAGE_D](STAGE_D_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [WHEEL_ERROR](WHEEL_ERROR_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [MOUNT_ERROR](MOUNT_ERROR_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [RELATIVE_SCALE](RELATIVE_SCALE_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [SENSOR_NOISE](SENSOR_NOISE_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [COMBINED_ERROR](COMBINED_ERROR_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [ROADMAP](ROADMAP_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [DEPLOYMENT](DEPLOYMENT_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |
| [ASSETS](ASSETS_SNAPSHOT_2026-10-05.md) | 整理前设计、操作或历次证据记录；不是现行入口 |

媒体历史补充：[MEDIA 快照](MEDIA_SNAPSHOT_2026-10-05.md)，含旧版对比来源和导出说明。

2026-10-07：[审核补修记录](REVIEW_FIXES_2026-10-07.md)，最终提交失败标志、根目录符号链接与范围外硬链接统计。
