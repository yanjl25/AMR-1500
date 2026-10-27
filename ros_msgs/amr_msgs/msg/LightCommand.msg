# 灯光命令：RK3576 → STM32。主控按工作状态（kFault/kCharging/kNormalRunning/…）
# 查表算好 4 灯位的 RGB/模式/频率后下发，STM32 直接渲染、不再做状态映射。
# 低频（状态切换或 1 Hz 保持），Best Effort / Volatile。
uint32 seq
# SET刷新指定主控层；CLEAR释放指定层，其他场景字段与有效期忽略。
uint8 SET=0
uint8 CLEAR=1
uint8 operation
# SET有效期100～10000ms，从STM32收到并接受命令计时；建议3000ms、1Hz刷新。
uint32 valid_for_ms
# 固定顺序：左前、右前、左后、右后；每灯位 R/G/B 目标强度 0~255。
# system_status回传仲裁后的目标场景，可能受更高优先级覆盖。
uint8[12] rgb
# 0常亮、1熄灭、2呼吸、3闪烁（与手册 model 编码一致，主控透传 JSON 值，勿转换）。
uint8[4] mode
uint8[4] freq_hz
# 优先级：0=NORMAL、1=CHARGING。SAFETY 由 STM32 本地急停逻辑独占，
# 主控下发 >=2 会被拒绝（本地安全闭环，见 接口规划.md）。
uint8 prio
