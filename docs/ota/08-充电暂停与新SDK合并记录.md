# 充电暂停与新SDK合并记录（2026-10-29）

用户指定f5b87e70c5bdb0bc918dcba9c3c835b8298d130d合入codex/ota；父提交d0e1019。仅离线合并、构建、校验，没有连接ST-Link、RK或车辆；用户要求暂停的实板备份继续暂停。

## 内容与处理

完整吸收充电零速保持、保留已建立回零参考、断充不重放旧命令、充电灯效与相关回归；保留OTA试运行/永久只读/IN03门控。充电暂停许可明确排除readonly及实际安全/手动/驱动阻塞。

唯一Git冲突为micro-ROS meta换行。采用本次提交新增Hard Liveliness ON/10000配置，同时保留与新SDK输入摘要一致的CRLF字节，未篡改SDK manifest。ROS字段、接口401和包0.4.1未变化。

新SDK由原firmware/build/liveliness_20261028/libmicroros只读取得，完整冻结到工作区deliverables/开发基线/OTA-SDK更新-2026-10-29；复制到OTA独立build/liveliness_20261028/libmicroros。新库SHA256=1b379b0498fe015ad30d72d29f1bd7bf9c5b1c6f35ce2edd25e293c99b1d6352，完整2123文件指纹、消息/meta、实际生成开关/10000ms及库身份均核对。原SDK与历史包保留不覆盖。

prepare_ota_workspace改由版本化基线配置指定SDK工作目录，缺省仍兼容旧路径；锁与全清单强校验保留。恢复测试使用新路径，覆盖原目录缺失时验证、头文件损坏、删除清单项拒绝。基线配置的原始源码起点字段为历史身份，SDK更新字段代表本批依赖，不混为同一版本。

## 验证和限制

完整主机68/68通过；修改SDK路径恢复用例后，使用正确CTest参数（含真实C解码器）复测2/2通过；五配置均编译且ELF布局检查通过。原始直接脚本调用的沙箱临时目录错误、漏传C解码器参数失败均保留，不登记通过。结果、构建号与Flash字节见[机器摘要](evidence/20261029-main-merge/summary.json)。

10秒Hard Liveliness是会话清理机制，不替代现有300ms命令停发停车。实际RK Agent扩展支持、旧会话清理、充电暂停和恢复行为尚未上板验证，不宣称实板通过。旧迁移草稿未含新SDK，不可与新应用混用；当前deployment_ready=false，维护窗口/当前实板双读救援/恢复验收仍待完成。

合并提交`23318b8`。新迁移草稿已封存于工作区deliverables/OTA研发/2026-10-29/主线f5b87e7合入/迁移草稿，2144文件verify与真实C元数据种子解码通过；生成头文件再核对Hard Liveliness启用/10000ms通过。草稿包含该合并提交源码及新SDK，未执行新的独立目录重建或实板验证。
