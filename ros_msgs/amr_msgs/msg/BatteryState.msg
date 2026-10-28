# BMS 电池状态；全部物理量采用整数工程单位。
uint32 uptime_ms
bool data_valid
bool bms_online
# 基础监测与全量电芯温度独立计龄，UINT32_MAX表示尚无对应样本。
uint32 sample_age_ms
uint32 temperature_age_ms
bool temperature_valid
int32 pack_mv
# 电流正值为放电、负值为充电，mA。
int32 pack_ma
# 0..1000 表示 0..100.0%。
uint16 soc_permille
# 全量监测中的最高电芯温度，单位 0.001 °C。
int32 temperature_mdegc
bool charging
