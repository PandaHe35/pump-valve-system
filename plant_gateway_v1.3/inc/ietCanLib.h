/*
 * ietcanLib.h
 *
 *  Created on: 2025 08 01
 *      Author: 刘宏伟
 */

#ifndef SRC_IETCANLIB_H_
#define SRC_IETCANLIB_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "global.h"

/********************************************************
                  CANF初始化结构体
*********************************************************/
struct CanmParam
{
    uint32_t baudRate;          /* 仲裁域波特率，单位 bps */
    int reserve1;               /* 备用 */
    int reserve2;               /* 备用 */
    int reserve3;               /* 备用 */
    int reserve4;               /* 备用 */
    int reserve5;               /* 备用 */
};
/********************************************************
                  CAN通信结构体定义
*********************************************************/
struct CanmMsg
{
    uint32_t ID;                /* 标识符, 标准帧: 0x00~0x7FF; 扩展帧: 0x00~0x1FFFFFFF */
    uint8_t RTR;                /* 帧类型, 0: 数据帧, 1: 远程帧 */
    uint8_t IDE;                /* 帧格式, 0: 标准帧, 1: 扩展帧 */
    uint8_t len;                /* 数据长度, CAN: 0~8 */
    uint8_t data[8];            /* 数据 (0-8字节) */
};
/********************************************************
                  CAN状态结构体定义
*********************************************************/
struct CanmStatus
{
    uint8_t busOff;             /* 0:bus on 1:bus off */
    uint8_t busIdle;            /* 0:bus busy 1:bus idle */
    uint8_t busErrorWarning;    /* 0:no error >=96 1:one or more error >=96 */
    uint8_t txFifoFull;         /* 0:fifo not full 1:fifo full */
    uint8_t busPassiveErr;      /* 0:no passive error 1:bus passive error */
    uint32_t recvErrCounter;    /* Receive Error Counter. */
    uint32_t tranErrCounter;    /* Transmit Error Counter. */
};
/********************************************************
                  CAN滤波结构体定义
*********************************************************/
struct CanmFilter
{
    uint8_t filterEnable;       /* 滤波器使能0:禁用 1:使能 */
    uint8_t stdExtEnable;       /* 帧格式滤波使能0:禁用 1:使能 */
    uint8_t stdExtFilter;       /* 帧格式滤波0:标准帧 1:扩展帧 */
    uint8_t rtrFilter;          /* 帧类型滤波0:数据帧 1:远程帧 */
    uint32_t ID;                /* 滤波ID */
    uint32_t Mask;              /* 滤波掩码 */
};
/********************************************************
                  CAN控制接口定义
*********************************************************/
int CANMOpen(uint8_t moduleType);                                       /* 打开设备 */

int CANMInit(uint8_t channel, struct CanmParam canfdParam);             /* 初始化CAN通道 */

int CANMReset(uint8_t channel);                                         /* 复位CAN通道 */

int CANMSend(uint8_t channel, struct CanmMsg canfdMsg);                 /* 发送数据 */

int CANMReceive(uint8_t channel, struct CanmMsg *pcanfdMsg);            /* 阻塞式接收数据 */

int CANMClearRecBuf(uint8_t channel);                                   /* 清空CAN缓存 */

int CANMGetStatus(uint8_t channel, struct CanmStatus *pcanStatus);      /* 获取CAN总线状态 */

int CANMPrintReg(uint8_t channel);                                      /* 打印CAN寄存器--调试用 */

int CANMSetFilter(uint8_t channel, struct CanmFilter canfdFilter);      /* 设置CAN滤波 */

int CANMClose();                                                        /* 关闭设备 */

uint16_t CANMGetDrvVer();                                               /* 获取驱动版本 */

uint16_t CANMGetFpgaVer();                                              /* 获取FPGA版本 */

uint16_t CANMGetLibVer();                                               /* 获取库版本 */

#ifdef __cplusplus
}
#endif
#endif /* SRC_IETCANLIB_H_ */
