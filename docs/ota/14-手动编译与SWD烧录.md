# 手动编译与SWD烧录

本流程用于正常联调＋QUERY版本，通过SWD维护烧录，不是网络OTA上传。车辆空载静止、支撑可靠、充电器断开、算法联调暂停、急停锁住、不操作IN03，SWD/Flash/SPI独占。新版具备自动回零及正常运动能力，烧录复位必须保持急停。

## 编译

在firmware-ota目录的PowerShell中执行，任一命令失败即停止：

```powershell
.\tools\build_ota_workspace.ps1 -Mode Host -RunTests
.\tools\build_ota_workspace.ps1 -Mode IntegrationQuery
# 仅需要重建研发Boot时执行；历史生产签名策略不适用本研发流程
.\tools\build_ota_workspace.ps1 -Mode Bootloader -UnsignedLab
```

应用位于build/ota-integrationquery，从0x08010000运行。不能将该BIN按0x08000000直接写入；也不能仅替换HEX而沿用旧版本/长度/CRC元数据。必须先用ota_migration.py prepare --app-policy integration-query封存匹配源码、SDK、Boot、应用及元数据，并verify。最新已封存包路径见本次交付说明；不使用可变build目录当作烧录输入。

## 统一手动入口

```powershell
# 路径需替换为本次真实的封存目录；Out必须是尚不存在的新目录
.\tools\flash_ota.ps1 -Draft "新包/迁移草稿" `
  -InstalledDraft "当前车版本/迁移草稿" -Rescue "已验证救援封存包" `
  -Out "新的计划记录目录"

# 审查计划并协调维护窗口后，换一个新Out目录明确执行
.\tools\flash_ota.ps1 -Draft "新包/迁移草稿" `
  -InstalledDraft "当前车版本/迁移草稿" -Rescue "已验证救援封存包" `
  -Out "新的烧录记录目录" -Execute
```

不加Execute时只做离线包校验和计划，不连接探针。Execute固定本车UID和探针编号，其他车辆必须先完善独立身份配置，不能直接复用。

执行顺序：精确旧HEX及3次运行状态核对→完整内部1MiB双读并核对已知上半区→短暂停核后NOR元数据8KiB双读并恢复→写入两个元数据扇区→写内部低512KiB→完整内部读回、选项字节和上半区核对→显式恢复运行或记录已运行状态→12秒启动观察→60个间隔1秒的急停静止样本核对。每阶段失败即停并保存已有结果，不自动回退、重试、清锁存或请求运动。

仅写内部0x08000000～0x0807FFFF、NOR0x700000～0x701FFF；保留上半内部Flash、其他NOR、选项字节。新鲜备份仅含完整内部和被覆盖的8KiB NOR，不声称重新双读了全部16MiB NOR；完整历史救援仍须通过清单校验。保存源码/SDK的迁移草稿不是现车救援备份。

SPI1已启用时拒绝进入维护暂停，不能强行抢占运行中QUERY。应先停止查询端并由维护人员安排安全的SPI释放/维护入口；脚本不自动重置或修改SPI所有权绕过检查。失败若已暂停内核或写入部分区域，保持急停并检查result.json、各阶段日志及读回记录，不能直接重复执行。成功后仍需另行安排实板运动、Service与QUERY验收；本流程不会释放急停或按IN03。

若内部写入已完整读回通过，但仅启动检查失败，维护人员核对后可以对同一记录目录使用`flash_ota.ps1 -CompleteStartup`（其余包参数不变，不加Execute）。只接受result.json明确记载failed_after=internal_written的同版计划；重新核对完整内部、选项及急停，再补启动与60样本观察，不调用任何Flash写入入口。原失败保留，另写startup-completion-result.json；已有补验记录拒绝重试。不是通用的失败恢复或回退命令。

复位后的GPIO时钟未开不能把IDR零值当作急停未按。运行中仅等待应用初始化GPIOG；暂停在复位处时只可保存/临时开启/恢复GPIOG时钟，且PG7必须为输入并连续读高，不改模式、上下拉或输出。已经运行时不额外resume；精确记录already_running/explicit_resume，不能推测编程器暂停到后续运行之间的具体原因。

## 验证与限制

自动测试覆盖默认离线、输出防覆盖、错误即停以及身份/许可/急停/速度/参考/保持/新鲜度门控。链接RAM占用不能代替现场栈堆余量；主机验证不代表复位、SPI恢复、Flash写入或运动验证通过。实际烧录证据另记在[合并与回归记录](07-主线合并与离线回归.md)。
