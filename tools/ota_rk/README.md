# RK独立OTA服务：首轮只读部署

当前默认配置只允许 `query` 和本地任务 `status`，拒绝上传、登记、取消及重启。禁止与 `--unsigned-lab` 同时启用。每次查询成功或失败都关闭设备连接，不占用两次查询之间的维护租约，不自动重试。STM32当前0xc64560ea也仅允许QUERY，尚未启用网络升级写入。

此服务与 `amr_debug`、`ros2_humble_arm64` 分离，不启动Agent，不加载ROS环境，不挂载 `/dev` 或业务工作区。容器UID/GID为1000:1000、根文件系统只读、无额外能力；只有独立数据目录可写。8891仅绑定RK的127.0.0.1，PC经SSH调用；STM32端口为192.168.58.100:8890。不能根据连接成功推断车辆允许维护：STM32仍检查实际急停、零许可、新鲜四轴零速等条件。

部署文件布局须保留 `tools/ota_tcp.py`、`tools/ota_package.py` 和 `tools/ota_rk/` 的相对位置。确认维护窗口后，先核对唯一Agent/业务容器、8891空闲、已有镜像和UID/GID。不要修改业务compose，不复用或覆盖已有未知的 `amr_ota`。

在RK的已封存发布目录中执行（镜像ID须以现场核实结果替换）：

```bash
export AMR_STM32_IP=192.168.58.100
export AMR_OTA_IMAGE=sha256:已核实的完整镜像ID
export AMR_OTA_DATA=/home/neardi/amr_ota/data
bash tools/ota_rk/start.sh
docker logs --tail 5 amr_ota
docker exec --user 1000:1000 amr_ota python3 /opt/amr_ota/ota_tcp.py call query
```

启动脚本禁止自动拉取镜像。启动日志应为 `query_only=true`、`unsigned_lab=false`，不得包含访问令牌。令牌在独立数据目录内由服务生成，权限600，不放入源码、发布包或交付日志。

PC手动只读查询（使用已有SSH登录方式，密码由终端交互输入）：

```powershell
ssh neardi@192.168.58.2 'docker exec --user 1000:1000 amr_ota python3 /opt/amr_ota/ota_tcp.py call query'
```

已有免密SSH时，也可用PC工具：`python tools/ota_pc.py --rk neardi@192.168.58.2 query`。该工具使用BatchMode，不读取或保存密码；未配置免密时不要声称此入口已验证。

有限次数取证可用仓库的 `tools/ota_query_check.py`。PC交互终端示例：

```powershell
python tools/ota_query_check.py --rk neardi@192.168.58.2 --interactive-auth --expect-build 0xc64560ea --expect-crc 1816097664 --count 20 --interval 1 --output query-check.jsonl
```

在RK运行该文件时省略 `--rk` 和 `--interactive-auth`。每条证据写入后立即flush/fsync；输出文件必须不存在。第一处命令退出、超时、非法响应或身份不匹配即停止，不重试。`PASSED_bounded_query_only`仅表示本轮指定次数通过，不代表长时、准入撤销或升级验收。交互认证应在真实终端使用；工具不接收或保存密码。

验收：核对固件身份/CRC、CONFIRMED、接口401/Boot ABI2/capabilities1；重复查询后仍可新建连接，数据目录无上传包/任务；既有Agent PID和业务容器ID不变。保存只读结果和容器检查字段，不保存令牌。首次验证不测试上传/复位/运动。全量升级、坏包、掉电仍需独立设计与验证。

撤销本服务只停止和删除 `amr_ota` 及其项目，不操作业务容器或Agent；先保留数据/部署记录。镜像和发布目录不自动删除。后续开启写入需单独配置审查，不能仅在此默认配置追加 `--unsigned-lab`。

FINISH故障复测时，先在连接ST-Link的PC另开终端运行增量只读采集器，再由单独已授权的工具执行上传：

```powershell
python tools/ota_finish_capture.py --elf "<实际封存包>/baseline/amr_firmware.elf" --expected-hex "<实际封存包>/baseline/amr_firmware.hex" --out build/本轮采集.jsonl --events build/本轮上传日志.jsonl --seconds 420 --interval 1 --tail-seconds 10
```

上述尖括号路径需要替换；`--events`指PC上传执行器实时追加的本地JSONL，支持command_failed、FAILED和PASS事件。先看到identity_verified_capture_starting且输出文件出现，再开始独立上传；采集器本身没有上传、复位、烧录或运动入口。该终端独占SWD，其他读取工具也不得并行占用。每条记录flush/fsync，第一处信号另存`.first-event.json`；目标首因出现后继续记录，控制端终态后再保留10秒，最长420秒。无events时按完整时长采集。输出必须是新文件，读取错误不重连；内核停止时只记录，不恢复。

新诊断固件含FINISH校验字节/CRC进度、返回码/起止时间、协议处理/emit结果及首个FINISH连接关闭原因。PC可解析旧版ELF，但旧版没有的新字段不会被编造。对外帧和ROS消息不变；emit成功只证明网络栈接受，不证明RK收到。RAM采样非原子，NRST来源不能由复位位独立认定；复位会清RAM，依靠PC已保存证据。`--layout-only`仅核对本地ELF布局，不接硬件。
