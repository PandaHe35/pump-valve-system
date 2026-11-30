/*************************************************************************************
 * gw_zb_proto.c —— 190905 ZigBee 应用层协议编解码
 *************************************************************************************/
#include "gw_zb_proto.h"

#include <string.h>

uint16_t gw_zb_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    size_t i;
    int b;

    if (!data && len)
    {
        return crc;
    }

    for (i = 0; i < len; i++)
    {
        crc ^= (uint16_t)data[i];
        for (b = 0; b < 8; b++)
        {
            if (crc & 1u)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            }
            else
            {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

static void put_u16le(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)(v & 0xFFu);
    p[1] = (uint8_t)((v >> 8) & 0xFFu);
}

static uint16_t get_u16le(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

int gw_zb_frame_build(uint8_t *out, size_t cap, uint32_t id, uint16_t device,
                      uint64_t timestamp, const uint8_t *data, uint8_t len)
{
    size_t total = (size_t)GW_ZB_OVERHEAD + len;
    uint16_t crc;
    int i;

    if (!out || cap < total)
    {
        return -1;
    }
    if (len && !data)
    {
        return -1;
    }

    out[0] = GW_ZB_H0;
    out[1] = GW_ZB_H1;

    out[2] = (uint8_t)(id & 0xFFu);
    out[3] = (uint8_t)((id >> 8) & 0xFFu);
    out[4] = (uint8_t)((id >> 16) & 0xFFu);
    out[5] = (uint8_t)((id >> 24) & 0xFFu);

    put_u16le(&out[6], device);

    for (i = 0; i < 8; i++)
    {
        out[8 + i] = (uint8_t)((timestamp >> (8 * i)) & 0xFFu);
    }

    out[16] = len;
    if (len)
    {
        memcpy(&out[17], data, len);
    }

    crc = gw_zb_crc16(out, total - 2);
    out[total - 2] = (uint8_t)(crc & 0xFFu);
    out[total - 1] = (uint8_t)((crc >> 8) & 0xFFu);

    return (int)total;
}

int gw_zb_frame_parse(const uint8_t *buf, size_t n, gw_zb_frame_t *out, size_t *consumed)
{
    size_t i = 0;

    if (consumed)
    {
        *consumed = 0;
    }
    if (!buf || !out)
    {
        return -1;
    }

    /* 搜索帧头，丢弃前导噪声 */
    while (i + 1 < n && !(buf[i] == GW_ZB_H0 && buf[i + 1] == GW_ZB_H1))
    {
        i++;
    }
    if (i + 1 >= n)
    {
        if (consumed)
        {
            /* 保留最后 1 字节：它可能是下一个 0x55 帧头的开始 */
            *consumed = (n > 0) ? n - 1 : 0;
        }
        return 0;
    }
    if (i > 0)
    {
        if (consumed)
        {
            *consumed = i;      /* 先让调用方丢弃噪声，下一轮再看帧头 */
        }
        return 0;
    }

    if (n < GW_ZB_OVERHEAD)
    {
        return 0;               /* 数据不足 */
    }

    uint8_t len = buf[16];
    size_t total = (size_t)GW_ZB_OVERHEAD + len;
    if (n < total)
    {
        return 0;               /* 数据不足 */
    }

    uint16_t crc_calc = gw_zb_crc16(buf, total - 2);
    uint16_t crc_recv = get_u16le(&buf[total - 2]);
    if (crc_calc != crc_recv)
    {
        if (consumed)
        {
            *consumed = 1;      /* 跳过当前 0x55，继续找下一个帧头 */
        }
        return -1;
    }

    out->id = (uint32_t)buf[2] |
              ((uint32_t)buf[3] << 8) |
              ((uint32_t)buf[4] << 16) |
              ((uint32_t)buf[5] << 24);
    out->device = get_u16le(&buf[6]);
    out->timestamp = 0;
    for (int k = 0; k < 8; k++)
    {
        out->timestamp |= ((uint64_t)buf[8 + k]) << (8 * k);
    }
    out->len = len;
    out->data = &buf[17];

    if (consumed)
    {
        *consumed = total;
    }
    return 1;
}

int gw_zb_build_ctl(uint8_t data[6], int32_t position_tenth, uint16_t valve_id)
{
    if (!data)
    {
        return -1;
    }
    data[0] = 0x00;             /* 命令码：190905 恒为 0 */
    data[1] = 0x00;             /* 未定义，固定 0 */
    put_u16le(&data[2], (uint16_t)(int16_t)position_tenth);
    put_u16le(&data[4], valve_id);
    return 0;
}

int gw_zb_build_connect(uint8_t data[1], uint8_t valve_id)
{
    if (!data)
    {
        return -1;
    }
    data[0] = valve_id;
    return 0;
}

int gw_zb_parse_status(const uint8_t *data, int len, gw_zb_status_t *out)
{
    if (!data || !out || len < 8)
    {
        return -1;
    }
    out->status = get_u16le(&data[0]);
    out->position_tenth = (int16_t)get_u16le(&data[2]);
    out->ai1 = (int16_t)get_u16le(&data[4]);
    out->ai2 = (int16_t)get_u16le(&data[6]);
    return 0;
}
