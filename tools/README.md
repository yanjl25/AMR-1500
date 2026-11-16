# 工具分类入口

本轮整理于2026-11-13，仅调整工具源码组织和兼容路径，不烧录、不连接车辆、不部署RK服务。100个既有入口已登记到[工具目录清单](工具目录清单.json)，其中88个Python实现迁入下列功能目录，12个独立文件/原生入口保持原样。

Python工具使用3.10及以上版本，与当前Humble调试环境一致；ROS、pyOCD、ELF解析等依赖仍按各工具用途准备，目录整理不会自动安装它们。

## 按功能找工具

| 目录 | 用途 | 常用入口 |
|---|---|---|
| [build/](build/) | 构建身份、布局检查、交接组包、追溯检查 | [布局检查](build/check_ota_layout.py)、[追溯检查](build/traceability_check.py) |
| [存储盘点与归档](build/storage_catalog.py) | 清点存储、生成计划、可逆移动旧零散文件 | 新工具仅提供分组入口，无根目录同名兼容壳；先plan再显式apply |
| [ota/](ota/) | 升级包、候选、维护烧录、QUERY及试运行观测 | [维护烧录](ota/ota_flash.py)、[封存组包](ota/ota_migration.py)、[PC通道](ota/ota_pc.py) |
| [board/](board/) | SWD会话、板卡状态、Flash备份/检查 | [SWD公共访问](board/swd_readonly.py)、[启动状态](board/startup_read.py)、[Flash备份](board/spiflash_backup.py) |
| [diagnostics/](diagnostics/) | 状态观察和UDP采集 | [机构有效性观察](diagnostics/amr_rotation_validity_watch.py)、[UDP接收](diagnostics/udp_log_listen.py) |
| [motion/](motion/) | 速度、停发、距离和组合动作测试 | [速度测试](motion/amr_velocity_test.py)、[停发测试](motion/amr_rx_timeout_test.py)、[组合测试](motion/amr_ground_combined_test.py) |
| [bench/](bench/) | 台架、机构标定、历史Action/旧协议联调工具及其检查函数 | 按原验证记录确认SDK、固件和参数；归类不表示已适用于当前协议 |
| [analysis/](analysis/) | 抓包/实验结果分析、资料提取和日志回放 | [日志回放](analysis/history_replay.py)、[停发分析](analysis/analyze_rx_timeout.py) |
| [rk/](rk/) | RK工具部署 | [日志部署](rk/deploy_history.py) |
| [ota_rk/](ota_rk/) | 既有独立OTA服务compose与启动资源 | 原路径保留，未重新部署 |

目录只说明用途，不授予设备操作权限。运动、复位、Flash访问和部署仍遵守工具本身的显式执行参数、身份匹配和现场条件；迁移未更改这些判断。

## 新旧命令

在固件仓库根目录使用分组路径；旧命令在兼容期继续有效：

```powershell
# 新路径：只显示参数，不连接设备
python tools/ota/ota_flash.py --help
python tools/motion/amr_velocity_test.py --help
python tools/rk/deploy_history.py --help

# 原命令继续有效
python tools/ota_flash.py --help
python tools/amr_velocity_test.py --help
python tools/deploy_history.py --help

# 原PowerShell构建入口保持原样
powershell -NoProfile -ExecutionPolicy Bypass -File tools/build_ota_workspace.ps1 -Mode Host -RunTests
```

根目录兼容入口只转发执行，不包含第二份实现。真实实现的`__file__`和代码位置指向分组文件，因此诊断工具记录的源码摘要不会仅对应一份入口壳。兼容层不改变cwd、命令行参数或异常退出行为；同目录模块导入及测试替换模块变量的行为保留。

兼容期文件数量会暂时增加。日常开发维护分组目录中的实现，新增工具不再把实现堆入根目录。根目录旧入口要等内部导入、文档/脚本引用和同事的命令全部迁移验收后才能撤除。

## 保留为独立文件的契约

以下文件保持内容与原路径，不改成转发壳：

- [amr_debug_monitor.py](amr_debug_monitor.py)：既有调试镜像按单文件COPY。
- [prepare_ota_workspace.py](prepare_ota_workspace.py)：SDK恢复验证支持只复制该文件到新工作区。
- [ota_tcp.py](ota_tcp.py)、[ota_package.py](ota_package.py)：OTA服务按两个独立文件挂载/交接。
- PowerShell、Shell入口与[FastDDS配置](fastdds_udp_only.xml)：原路径保留；既有封存包、镜像及RK部署没有改写。

`工具目录清单.json`的`original_sha256`是迁移前版本的审计对照，不是要求未来代码永远不变的锁文件。

## 交接或单独复制工具

旧入口依赖本仓的分组实现，不能仅复制一个转发壳到另一台机器。可以整体复制tools目录，也可以导出本地Python导入依赖闭包：

```powershell
python tools/tool_catalog.py list --category ota
python tools/tool_catalog.py export --entry ota_pc.py --out build/tool-exports/ota-pc-v1
python tools/tool_catalog.py export --entry amr_velocity_test.py --entry amr_rx_timeout_test.py --out build/tool-exports/velocity-v1
```

输出为扁平的真实源码、FastDDS配置及`工具导出清单.json`，包含SHA256和tools之外的Python依赖列表；拒绝覆盖已有目录。它不执行导出的程序，也不自动安装依赖。仅覆盖tools目录内的Python模块和已列DDS资源，不包含本仓其他Python包、SDK、固件、ELF、机构标定、原理图或专用观测器二进制。例如日志回放还依赖`rk3576.recorder`源码；依赖列表不等于可以全部pip安装的第三方包名。依赖完整工程的工具仍需对应源码和输入文件，不能把工具导出当成已完成实板验收的独立测试包。

辅助文件`_tool_entry.py`仅负责兼容转发，`tool_catalog.py`仅负责列目录和文件导出；本轮没有引入通用插件框架。详细设计与历史验证继续在[固件文档入口](../docs/README.md)维护。

主线后续合入若修改了原tools根目录脚本，应把功能修改合入清单指定的真实实现，保留旧入口的转发职责；不要用旧完整脚本覆盖兼容入口而形成两份实现。合并后检查新旧命令、模块导入和独立导出，再执行适用回归。

## 存储盘点与可逆归档

```powershell
# 只读盘点与清单核验，输出项目JSON索引
python tools/build/storage_catalog.py inventory --workspace "E:/200 project/45 AMR" --out "E:/200 project/45 AMR/docs/存储目录清单.json" --verify-manifests

# 只生成计划：超过24小时、无当前文本/进程引用的OTA build直属零散文件
python tools/build/storage_catalog.py plan --workspace "E:/200 project/45 AMR" --out "E:/200 project/45 AMR/归档/新批次/归档计划.json"

# 默认仍为审阅；明确执行时才追加 --execute
python tools/build/storage_catalog.py apply --plan "E:/200 project/45 AMR/归档/新批次/归档计划.json" --destination "E:/200 project/45 AMR/归档/新批次/零散资料"
python tools/build/storage_catalog.py restore --manifest "E:/200 project/45 AMR/归档/已有批次/零散资料/移动清单.json"
```

执行会再次检查引用、活跃进程、时间和每个文件的SHA；移动后再验SHA，写原路径到新路径的映射。只允许在本工作区内操作，归档目录必须位于`归档/`，不会移动目录、删除数据、改写交付包或覆盖还原位置的新文件。SDK锁文件、救援/备份相关文件、二进制及近期资料保留。Windows重解析点（含WSL链接）不跟随。

引用扫描覆盖当前可读文本，不解释ZIP内部、动态路径和进程内存；归档中的历史一次性脚本不应直接作为新操作入口，需要复现时按清单恢复原路径并核对当时环境。目录逻辑长度不是实际可回收空间，校验摘要也不等于实板验收。当前主线工作区、已配置构建目录、SDK与备份一律只登记保留。


## 根目录规范引用与快照

[引用检查/导出工具](build/check_upstream_documents.py)读取[上游文档引用清单](../docs/上游文档引用.json)，核对唯一根目录来源、消费者链接/显式锚点和UTF8/LF摘要。日常文档只用链接，不复制正文；根目录修改后链接就是新原文，检查摘要漂移时需核对下游影响后刷新锁。参数契约检查器已接入此检查；不意味着已部署服务或代码会自动跟随文档变更。

```powershell
python tools/build/check_upstream_documents.py
python tools/build/check_upstream_documents.py --refresh-lock
python tools/build/check_upstream_documents.py --export "E:/200 project/45 AMR/deliverables/车体管理工具设计交接-新批次.zip"
```

导出拒绝覆盖，含根目录原文、引用锁及所需参数/OTA资料和文件SHA。它是不可变交接快照，不回写来源，不替代完整固件、SDK或救援包；只核验登记引用边，不声称检查了所有历史链接。独立克隆缺上游来源时应补齐匹配文档或使用完整导出布局，不跳过检查假装已同步。
