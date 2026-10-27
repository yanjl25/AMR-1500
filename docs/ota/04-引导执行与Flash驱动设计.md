# 引导执行与Flash驱动设计

OTA-WP03在[离线核心](02-分区契约与离线核心设计.md)基础上实现可执行调度、NOR协议和独立引导目标；先完成离线与交叉编译，所有实板项保持未验证。

## 职责、接口与恢复

`interfaces/ota_boot.h`定义同步单执行者存储回调：NOR读/擦4KiB/页内写复用既有IO；内部应用读、整应用擦除、写由平台提供；feed用于有界长循环看门狗服务。禁止ISR调用及并发Flash访问，无堆分配，工作缓冲256字节。返回BOOT_ACTIVE/BOOT_TRIAL仅是已经验证的跳转意图；IO失败或不确定状态返回维护，不直接跳转。

引导执行：载入元数据→完整流式验证内部/候选/回退镜像→按状态操作。STAGED先备份旧active并完整验证后提交BACKUP_READY；提交INSTALLING成功后才擦内部扇区4～7；从candidate+64复制并完整验证后提交TRIAL；提交attempts=1后才返回试启动意图。重启看到未确认试运行，先提交RESTORING，完整复制回退镜像并验证，再提交CONFIRMED。每次恢复重做完整应用擦写，不依赖易撕裂的页进度。任何状态提交失败立即停止；最终提交成功但读回失败由下次启动重读裁定。

初始登记与候选登记为显式维护API，须验证实际内部镜像；空元数据不会自动初始化。应用确认API仅在试运行次数为1且实际内部candidate校验成功时提交CONFIRMED，调用者仍须完成业务自检；本轮不自动把“进入main”当作自检完成，不接入业务应用确认时序。

开发包仍无身份认证。引导编译默认拒绝未签名候选；显式研发构建开关才允许。默认模式可以启动已登记的confirmed基线；不会安装未签名候选。试运行候选无法通过策略时回退旧镜像。本设计不是安全启动实现，生产签名及防降级门禁保留。

## 外部NOR契约

`interfaces/ota_nor.h`＋`drivers/storage/ota_nor.c`只依赖SPI事务/毫秒时钟/feed回调，不依赖HAL。仅识别已读到的EF4018；0x700000～0x8FFFFF之外的03读、20擦、02写都拒绝。只用9F/05/35/15读取、06写使能、02页编程、20扇区擦除；不写状态寄存器，不解除保护，不整片擦除。SR1保护位、SR2 CMP/SRP1或SR3 WPS不符合预期即拒绝写入。

每个事务始终释放CS；WREN后核对WEL；单次读1～256字节，页写不跨256字节，先检查不能0→1，再编程、等待WIP清零并读回；擦除4KiB对齐并逐块验证全FF。任何IO/超时使驱动失效，重新初始化前不得继续访问。时限为工程保守限额：SPI单字节20ms、NOR就绪/页写100ms、4KiB擦除2000ms；不是已测性能。实际料号后缀与最坏时序仍待实板/资料核对。协议依据[Winbond官方资料入口](https://winbond.com/hq/support/documentation/?__locale=en&category=%2F.categories%2Fresources%2Fdatasheet%2F&family=%2Fproduct%2Fcode-storage-flash-memory%2Fserial-nor-flash%2Findex.html&line=%2Fproduct%2Fcode-storage-flash-memory%2Findex.html&pno=W25Q128JV)。

## STM32适配与独立目标

独立工程`bootloader/CMakeLists.txt`不链接RTOS/LwIP/micro-ROS。沿用厂商启动与SystemInit；HSI16MHz轮询SPI1，PA5=SCK、PB4=MISO、PB5=MOSI、PD3=CS，引脚依据既有Flash实读工具；CS先置高。PF8先置低，保持OUT00线圈关闭的NC供电约定；不初始化CAN或发送运动命令。其他输出保持复位状态；机构保持验收仍按用户决定跳过、未验证。

内部Flash仅接受0x08010000～0x0807FFFF，逐字节x8编程，擦除仅扇区4～7。关键等待/启动操作整个放入SRAM `.ramfunc`，启动时随`.data`复制；禁止中断，使用DWT时钟和直接IWDG喂狗，不调用Flash驻留函数。若BSY超8秒，在SRAM请求系统复位且停止喂狗，不返回Flash继续取指。实际电压、擦除时间、IWDG/LSI余量及欠压行为待硬件验证。约束依据[ST RM0090](https://www.st.com/resource/en/reference_manual/rm0090-stm32f4xx-reference-manual-stmicroelectronics.pdf)。

Boot不改变PLL，只接受复位后的HSI状态；IWDG采用约2秒名义超时，LSI启动/寄存器更新等待有界。维护模式不启动应用，留RAM诊断值并喂狗等待SWD维护，无网络维护协议。跳转前停SPI/DWT/SysTick、清NVIC使能/挂起、恢复向量/MSP/CONTROL/BASEPRI并在汇编末尾开中断后分支到已验证Reset_Handler；不在C函数换栈后继续访问局部变量。

## 文件清单与验证

|文件|职责与允许依赖|验证|
|---|---|---|
|interfaces/ota_boot.h，services/update/ota_boot.c|流式验证、备份/安装/恢复、显式登记/确认；仅OTA公共接口与标准C|OTA-TC06主机存储模型、每次IO及半写失败后重启|
|interfaces/ota_nor.h，drivers/storage/ota_nor.c|有界NOR协议；仅标准C及OTA接口|OTA-TC07事务模型：范围/分页/WEL/WIP/保护/IO失败/回读|
|bootloader/boot_main.c|启动、诊断、维护与跳转意图调度；Boot私有平台|OTA-TC08 ARM独立构建/ELF|
|bootloader/boot_port.h，bootloader/boot_port.c|GPIO/SPI/DWT/IWDG、内部RAM擦写、跳转汇编；CMSIS/OTA公共接口|OTA-TC08 RAM段及调用检查；目标硬件待验证|
|bootloader/STM32F407_boot.ld，bootloader/CMakeLists.txt|64KiB引导、RAM函数复制、独立构建|OTA-TC08容量/向量/不越界|
|tests/unit/test_ota_boot.c，tests/unit/test_ota_nor.c|存储/协议桩与故障注入；不调用设备|主机自动执行|

OTA-REQ06：所有内部擦写前已存在完整回退副本及持久化INSTALLING；故障注入每个IO点恢复后只能得到完整旧/新镜像或维护，不能返回半镜像启动。

OTA-REQ07：NOR跨界、未对齐、跨页/超页、保护、忙超时、WEL缺失及传输失败均拒绝；不得出现状态寄存器修改或OTA范围外事务。

OTA-REQ08：引导目标向量0x08000000，全部Flash加载段小于0x08010000；busy关键代码在SRAM，跳转清理和Watchdog代码可静态检查。编译通过不等于实板擦写/跳转通过。

本工作包离线完成后仍需：偏移基线应用维护准入与确认时序、RAM运行/喂狗/中断实测、首次SWD迁移/恢复包、真实断电注入、生产签名以及PC→RK→STM32传输链路。未满足这些项不发布可用OTA版本。

## 本轮验证实例与待实测约束

OTA-TC06：1024字节旧镜像与1536字节候选，完整安装/确认、未确认回退；对安装126次IO、回退69次IO各逐点注入失败，擦/写操作先执行前半内容再失败；清故障重启后核验实际内部镜像CRC/向量，结果仅完整旧/新或维护。每次内部擦除的模型回调还独立核验元数据已是INSTALLING/RESTORING且外部完整回退镜像有效。不是对全部内部Flash字节的穷举断电实验。

OTA-TC07：NOR事务模型覆盖范围/零长/超长/跨页、SR保护、WEL缺失、WIP超时及毫秒回绕、坏回读；对16字节页编程流程全部83个SPI字节逐点传输失败，必须CS释放、驱动失效且后续不再发事务。片选内只允许已列明操作码，寻址回调断言所有地址在2MiB内。不是实板SPI电气验证。

OTA-TC08：默认/显式UnsignedLab两种Boot及普通/偏移应用都构建；ELF自动检查64KiB界限、RAM函数复制符号、无外部调用/无可写可执行LOAD段、换栈及中断交接汇编。Boot使用独立链接脚本与-nostartfiles，不带业务RTOS或无用stdio运行时，保留构造数组遍历钩子。

250kHz是当前研发SPI配置，完整448KiB镜像仅数据传输理论下界约14.7秒，尚不满足任何已验收的上电启动时限。后续需确认产品启动预算、验证更高SPI频率并测量整次引导/安装时长。2秒IWDG、8秒内部BSY截止及NOR时限均为待实测工程配置；未满足目标证据前不生成可部署迁移包。
