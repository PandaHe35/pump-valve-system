/*************************************************************************************
 * Description  :
 * Version      : 0.0.1
 * Author       : ZhangXuhui
 * Date         : 2026-01-29 09:43:13
 * LastEditors  : ZhangXuhui
 * LastEditTime : 2026-03-30 18:06:14
 * FilePath     : \\iet_ecu\\shared_memory.h
 * CompanyName  : 上海嘉瑞微电子有限公司
 * Copyright © 2026 Shanghai Jarue Microsystem Co. Ltd. All rights reserved.
 *************************************************************************************/
#ifndef SHARED_MEMORY_H
#define SHARED_MEMORY_H

#include "error_codes.h"
#include <stdint.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <sys/sem.h>

#define SHM_KEY                         0x1234  // 共享内存键值
#define SEM_KEY                         0x5678  // 信号量键值

// 共享内存配置宏
#define MAX_DI_DATA_SIZE                256     // 数字输入数据最大大小
#define MAX_DO_DATA_SIZE                256     // 数字输出数据最大大小
#define MAX_AI_DATA_SIZE                256     // 模拟输入数据最大大小
#define MAX_AO_DATA_SIZE                256     // 模拟输出数据最大大小
#define MAX_PI_DATA_SIZE                256     // 模拟输入数据最大大小
#define MAX_RESERVE_SIZE                512     // 保留区域最大大小
#define MAX_BLADES                      50      // 最大扩展模块数量
#define MAX_EVENT_NUM                   512     // 最大事件数量

#define MAX_AC_DI_CHANNELS              8       // AC模块数字输入通道数量
#define MAX_DI_CHANNELS                 24      // DI模块数字输入通道数量
#define MAX_SOE_DI_CHANNELS             24      // SOE模块数字输出通道数量
#define MAX_CAN_CHANNELS                8       // CAN模块通道数量
#define MAX_RS485_CHANNELS              4       // RS485模块通道数量

#define MAX_IP_NUM                      5       // 最大IP地址数量

typedef struct
{
    int32_t blade_id;           // 扩展模块ID
    int32_t blade_type;         // 扩展模块类型
    int32_t is_online;          // 在线状态 0-离线 1-在线，模块地址为0表示无效
} blade_map_t;

typedef struct
{
    uint8_t channel;                // 事件通道号
    uint8_t type;                   // 触发类型 01-上升沿 02-下降沿 03-双沿触发
    uint64_t timestamp;             // 事件发生时间戳
} event_di_t;

typedef union
{
    // AC 模块事件数据结构体
    struct
    {
        // 状态反馈
        int8_t event_fas_done;                      // 并车事件完成标志，0-未完成，1-完成
        int8_t event_fas_info_voltage;              // 调压标志 02-升压 01-降压 00-不调
        int8_t event_fas_info_speed;                // 调速标志 02-升频 01-降频 00-不调
        event_di_t event_di[MAX_AC_DI_CHANNELS];    // DI事件数据，包含8个DI通道的事件数据
    } ac_event;

    // DI 模块事件数据结构体
    struct
    {
        event_di_t event_di[MAX_DI_CHANNELS];           // DI事件数据，包含24个DI通道的事件数据
    } di_event;

    // SOE 模块事件数据结构体
    struct
    {
        event_di_t event_soe[MAX_SOE_DI_CHANNELS];      // SOE事件数据，包含24个DI通道的事件数据
    } soe_event;
} event_struct_t;

typedef union
{
    // AC 模块事件数据结构体
    struct
    {
        int8_t event_valid;                         // 事件数据有效标志，0-无效，1-有效
        int8_t event_cmd_fas;                       // 并车命令标志 0-退出并车，1-投入并车
        int8_t event_cmd_direction;                 // 并车方向 00-U1电网侧、U2电网侧； 01-U1机组侧、U2电网侧
    } ac_event;
} cmd_event_t;

// 共享内存数据结构
typedef struct
{
    uint8_t diData[MAX_DI_DATA_SIZE];           // 数字输入数据,扩展模块->共享内存
    uint32_t doData[MAX_DO_DATA_SIZE];          // 数字输出数据,共享内存->扩展模块
    uint16_t aiData[MAX_AI_DATA_SIZE];          // 模拟输入数据,扩展模块->共享内存
    uint16_t aoData[MAX_AO_DATA_SIZE];          // 模拟输出数据,共享内存->扩展模块
    uint32_t piData[MAX_PI_DATA_SIZE];          // 模拟输入数据,扩展模块->共享内存
    uint16_t aoReData[MAX_AO_DATA_SIZE];        // 模拟输出反馈数据,扩展模块->共享内存
    blade_map_t blade_map[MAX_BLADES];          // 扩展模块ID和类型映射表
    int32_t canfd_status[2];                    // CAN FD 状态 0-在线 1-离线
    int32_t blade_ready_flag;                   // 扩展模块数据准备就绪标志，0-未准备好，1-准备好
    int32_t blade_tpdo_enable;                  // 扩展模块控制输出使能标志，0-禁止控制，1-允许控制
    int32_t is_control;                         // 应用控制标志，0-不控制，1-控制
    uint32_t ip_addrs[MAX_IP_NUM];              // IP地址列表,0-sync 1-net1 2-net2 3-net3 4-net4
    event_struct_t event_t[MAX_EVENT_NUM];      // 事件数据，包含最大50条事件记录
    cmd_event_t cmd_event[MAX_EVENT_NUM];       // 命令事件数据，包含AC模块的命令事件
    uint32_t ecu_state;                         // ECU状态，包含ECU状态位
    uint16_t can_baud[MAX_CAN_CHANNELS];        // CAN波特率 { 125, 250, 500, 1000 }
    uint32_t rs485_baud[MAX_RS485_CHANNELS];    // RS485波特率 { 9600, 19200, 38400, 57600 }
    // 保留区域，扩展模块可以自定义使用
    uint8_t reverse[MAX_RESERVE_SIZE];          // 保留数据区域
} shared_memory_data_t;

/**
 * @brief 初始化共享内存
 * @return 成功返回SUCCESS，失败返回错误码
 */
int init_shared_memory(void);

/**
 * @brief 关闭共享内存
 */
void close_shared_memory(void);

/**
 * @brief 加锁共享内存
 * @return 成功返回SUCCESS，失败返回错误码
 */
int lock_shm();

/**
 * @brief 解锁共享内存
 * @return 成功返回SUCCESS，失败返回错误码
 */
int unlock_shm();

/**
 * @brief 获取共享内存地址
 * @return 共享内存地址，失败返回NULL
 */
void *get_shared_memory_addr();
void close_shared_memory();

#endif // SHARED_MEMORY_H
