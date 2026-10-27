/**
 * @file    bms_device.h
 * @brief   L2 BMS 设备层 —— 百维 BMS 私有协议的组帧 / 拆帧 / 校验 / 解析。
 *
 * 协议依据：《BMS 串口通信协议》版本 A5（百维科技），要点与超时降级分档见
 * `docs/bms-protocol-notes.md`。本层只负责"字节 ↔ 字段"，**不含传输** ——
 * 传输（以太网转 RS485 串口服务器）由上层接入，本层接口因此设计成纯函数，
 * 可以在主机上单测。
 *
 * 帧格式（9600bps、8N1、小端；手册要求请求前至少一个空闲符）：
 *
 *   SOI(0x7F) ADD(0x10) VER(0x02) LEN FUN MSG CKS
 *
 *   LEN  = 整帧长度（含 SOI…CKS）
 *   CKS  = 对 SOI…MSG 各字节累加，取补码（(uint8_t)(0 - sum)）
 *   错误应答：FUN 回 0x00 并取消 MSG；执行应答：LEN=0x07，MSG=0x01/0x02
 *
 * ⚠️ 电芯串数是 **15**，不是协议示例的 16 —— 任何按 16 硬编码的地方都是 bug。
 */
#ifndef AMR_BMS_DEVICE_H
#define AMR_BMS_DEVICE_H

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 帧常量                                                              */
/* ------------------------------------------------------------------ */

#define AMR_BMS_SOI      0x7Fu
#define AMR_BMS_ADD      0x10u
#define AMR_BMS_VER      0x02u

#define AMR_BMS_FUN_MON2    0x11u  /**< 监控2：常规轮询（手册指定给系统控制器） */
#define AMR_BMS_FUN_MON3    0x12u  /**< 监控3：全量诊断（含每芯电压）           */
#define AMR_BMS_FUN_STATE   0x14u  /**< 读电池状态信息（只取故障位）            */
#define AMR_BMS_FUN_CURRENT 0x15u  /**< 读电流值                                */
#define AMR_BMS_FUN_CELLS   0x16u
#define AMR_BMS_FUN_TEMP    0x17u
#define AMR_BMS_FUN_CAPACITY 0x18u
#define AMR_BMS_FUN_SWITCH  0x1Cu  /**< 实车响应异常，仅用于诊断 */
#define AMR_BMS_FUN_PRODUCT 0x20u  /**< 读产品信息（启动自检）                  */
#define AMR_BMS_FUN_SERIAL  0x21u  /**< 读序列号（启动自检）                    */

/** 无参数请求帧固定 6 字节；缓冲上限留裕量。 */
#define AMR_BMS_REQ_MAX    8u
#define AMR_BMS_RSP_MAX    255u
#define AMR_BMS_CELLS_MAX  32u
#define AMR_BMS_TEMPS_MAX  32u

/* ------------------------------------------------------------------ */
/* 解析结果                                                            */
/* ------------------------------------------------------------------ */

typedef struct {
    bool         valid;         /**< 帧与字段有效，不代表处于安全工作范围 */
    amr_mv_t     pack_mv;       /**< 总电压，mV（BMS 给 10mV，此处已 ×10）     */
    amr_ma_t     pack_ma;       /**< 电流，mA；**+ 放电 / - 充电**（已反号）    */
    uint16_t     soc_permille;  /**< SOC，0～1000（= 剩余电量/总容量）          */
    amr_mdegc_t  temp_max;      /**< 最高电芯温度，0.001 ℃                    */
    amr_mdegc_t  temp_min;      /**< 最低电芯温度，0.001 ℃                    */
    amr_mv_t     cell_max_mv;
    amr_mv_t     cell_min_mv;
    uint16_t     cycles;        /**< 循环次数                                 */
    uint16_t     remain_ah;     /**< 剩余电量，0.1 Ah                          */
    uint16_t     capacity_ah;   /**< 总容量，0.1 Ah                            */
    bool         charging;      /**< 充电标志（状态信息 Bit0）                 */
    uint8_t      switch_state;  /**< 开关状态（Bit6 充电 / Bit7 放电）         */
    uint8_t      status[4];     /**< 电池状态信息原始 4 字节（故障位由上层判） */
} bms_mon_t;

/** 完整监测：温度来源分开保留，不能与监控2的汇总温度等同。 */
typedef struct {
    bms_mon_t mon;               /**< pack_mv 为电芯电压之和 */
    uint8_t cell_count;
    uint16_t cell_mv[AMR_BMS_CELLS_MAX];
    uint32_t balance_bits;
    uint8_t cell_temp_count;
    amr_mdegc_t cell_temp[AMR_BMS_TEMPS_MAX];
    uint8_t mos_temp_count;
    amr_mdegc_t mos_temp[AMR_BMS_TEMPS_MAX];
    bool cell_temp_valid;        /**< 无电芯温感时 mon.temp_* 不可使用 */
} bms_full_t;

/** 独立查询结果；只使用 function 对应字段，0x17 温感映射尚未确认。 */
typedef struct {
    bool valid;
    uint8_t function;
    uint8_t status[4];
    amr_ma_t pack_ma;
    uint8_t cell_count;
    uint16_t cell_mv[AMR_BMS_CELLS_MAX];
    uint32_t balance_bits;
    uint8_t temp_count;
    amr_mdegc_t temp[AMR_BMS_TEMPS_MAX];
    uint16_t cycles, remain_ah, capacity_ah, soc_permille;
    uint8_t switch_state;
} bms_aux_t;

/** 每条 TCP 连接独立持有；无堆分配，最多缓存一帧。 */
typedef struct {
    uint8_t bytes[AMR_BMS_RSP_MAX];
    unsigned used;
    uint32_t rejected_bytes;
} bms_stream_t;

/* ------------------------------------------------------------------ */
/* 接口（全部纯函数，可在主机单测）                                     */
/* ------------------------------------------------------------------ */

/**
 * @brief 构造一条无参数请求帧（含 CKS）。
 *
 * @param fun  功能码（`AMR_BMS_FUN_*`）
 * @param out  输出缓冲
 * @param cap  缓冲容量，需 ≥ 6
 * @return 帧长度（字节）；0 表示 `fun` 不被支持或 `cap` 不足。
 */
unsigned amr_bms_build_req(uint8_t fun, uint8_t out[], unsigned cap);

/**
 * @brief 校验一条完整帧的 CKS 与结构。
 *
 * @param frame 完整帧（含 SOI…CKS）
 * @param len   帧长度
 * @return true = SOI/ADD/VER 正确、LEN 一致、CKS 匹配。
 */
bool amr_bms_verify(const uint8_t *frame, unsigned len);

/**
 * @brief 解析 0x11「监控2」（单位换算、字段关系检查；保护阈值由上层判断）。
 *
 * @param frame 完整帧
 * @param len   帧长度
 * @param out   [out] 解析结果
 * @return AMR_OK / AMR_ERR_PARAM（帧结构不对）/ AMR_ERR_CRC / AMR_ERR_RANGE
 */
amr_rc_t amr_bms_parse_mon2(const uint8_t *frame, unsigned len, bms_mon_t *out);

amr_rc_t amr_bms_parse_mon3(const uint8_t *frame, unsigned len, bms_full_t *out);
/** 支持 0x14/15/16/17/18/1C；所有失败均清空 out，不发布部分数据。 */
amr_rc_t amr_bms_parse_aux(const uint8_t *frame, unsigned len, bms_aux_t *out);

void amr_bms_stream_reset(bms_stream_t *stream);
/**
 * 逐字节输入，支持半包/粘包。true 时向 frame/len 写入一条已校验的帧。
 * frame 至少 AMR_BMS_RSP_MAX 字节。FUN=0 的合法6字节错误帧也输出。
 * 错帧逐字节重同步；合法帧头声明较大长度但不完整时，上层应在请求超时、
 * 断线/重连时 reset，防止旧半包混入新事务。输出仍须按待响应功能码解析。
 */
bool amr_bms_stream_feed(bms_stream_t *stream, uint8_t byte,
                         uint8_t frame[AMR_BMS_RSP_MAX], unsigned *len);

#endif /* AMR_BMS_DEVICE_H */
