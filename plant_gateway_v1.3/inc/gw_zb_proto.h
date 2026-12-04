/*************************************************************************************
 * gw_zb_proto.h —— 190905 ZigBee 应用层协议（纯逻辑，不依赖串口）
 *
 * 帧格式（与 190905 的 msg_deal.c 完全一致，低字节在前）：
 *   55 AA | ID(4) | Device(2) | Timestamp(8) | Len(1) | Data(Len) | CRC16(2)
 *
 * CRC：CRC-16/MODBUS，初值 0xFFFF，反射多项式 0xA001；低字节先发。
 * 已用 190905 的查表法交叉验证（`crc16("123456789") == 0x4B37`）。
 *
 * 四阀报文：
 *   连接请求  0x08010FFF  Device=主站(1)   Data = 阀门ID(1B)
 *   连接应答  0x08010FFF  Device=阀门ID
 *   控制      0x08010100  Device=阀门ID    Data[6] = {0,0, 开度x10(i16), 阀门ID(i16)}
 *   状态回读  0x00010100  Device=阀门ID    Data[8] = {状态(u16), 开度x10(i16), AI1(i16), AI2(i16)}
 *
 * 本文件只做编解码，不打开串口、不配置模块；串口层见 gw_zigbee.c。
 *************************************************************************************/
#ifndef GW_ZB_PROTO_H
#define GW_ZB_PROTO_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define GW_ZB_H0                0x55
#define GW_ZB_H1                0xAA
#define GW_ZB_OVERHEAD          19      /* 不含 Data 的固定开销 */
#define GW_ZB_MAX_DATA          255
#define GW_ZB_MAX_FRAME         (GW_ZB_OVERHEAD + GW_ZB_MAX_DATA)

#define GW_ZB_ID_CTL            0x08010100u
#define GW_ZB_ID_CTL_REQ        0x00010100u
#define GW_ZB_ID_CON            0x08010FFFu
#define GW_ZB_ID_CON_REQ        0x08010FFFu

#define GW_ZB_UNIT_ID           1       /* 190905 主站 Unit_ID；连接帧的 Device 字段 */

/* 阀门状态位（190905 __ltq_dev.state.bits） */
#define GW_ZB_ST_CLOSE_JX       (1u << 0)
#define GW_ZB_ST_OPEN_JX        (1u << 1)
#define GW_ZB_ST_OVER_LJ        (1u << 2)
#define GW_ZB_ST_CLOSE_OVER_LJ  (1u << 3)
#define GW_ZB_ST_OPEN_OVER_LJ   (1u << 4)
#define GW_ZB_ST_FAULT_MODE     (1u << 5)
#define GW_ZB_ST_NEAR_MODE      (1u << 6)
#define GW_ZB_ST_FAR_MODE       (1u << 7)
#define GW_ZB_ST_OFF_MODE       (1u << 8)
#define GW_ZB_ST_NONEFAR_MODE   (1u << 9)
#define GW_ZB_ST_MOTER_HOT      (1u << 10)
#define GW_ZB_ST_LTQ_RUN        (1u << 11)
#define GW_ZB_ST_MIDDLE1        (1u << 12)
#define GW_ZB_ST_MIDDLE2        (1u << 13)

/* 故障位掩码：与 v1.0 的判据保持一致 */
#define GW_ZB_ST_FAULT_MASK     (GW_ZB_ST_FAULT_MODE | GW_ZB_ST_OVER_LJ | \
                                 GW_ZB_ST_CLOSE_OVER_LJ | GW_ZB_ST_OPEN_OVER_LJ | \
                                 GW_ZB_ST_MOTER_HOT)

typedef struct
{
    uint32_t       id;
    uint16_t       device;
    uint64_t       timestamp;
    uint8_t        len;
    const uint8_t *data;        /* 指向输入缓冲区内部，不拥有内存 */
} gw_zb_frame_t;

typedef struct
{
    uint16_t status;
    int16_t  position_tenth;    /* 0.1 % */
    int16_t  ai1;               /* kPa */
    int16_t  ai2;               /* kPa */
} gw_zb_status_t;

/* CRC-16/MODBUS */
uint16_t gw_zb_crc16(const uint8_t *data, size_t len);

/* 组帧。返回总字节数；容量不足返回 -1。 */
int gw_zb_frame_build(uint8_t *out, size_t cap, uint32_t id, uint16_t device,
                      uint64_t timestamp, const uint8_t *data, uint8_t len);

/*
 * 从字节流中取出一个完整帧。
 * 返回  1：取到一帧，*consumed 为该帧长度；
 *       0：数据不足，需要继续读，*consumed 为可丢弃的前导字节数；
 *      -1：CRC/长度错误，*consumed 为建议丢弃的字节数（已跳过帧头）。
 * 遇到噪声会自动搜索 55 AA 重新同步。
 */
int gw_zb_frame_parse(const uint8_t *buf, size_t n, gw_zb_frame_t *out, size_t *consumed);

/* 报文负载构造/解析 */
int gw_zb_build_ctl(uint8_t data[6], int32_t position_tenth, uint16_t valve_id);
int gw_zb_build_connect(uint8_t data[1], uint8_t valve_id);
int gw_zb_parse_status(const uint8_t *data, int len, gw_zb_status_t *out);

#ifdef __cplusplus
}
#endif

#endif /* GW_ZB_PROTO_H */
