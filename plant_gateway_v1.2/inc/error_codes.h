#ifndef ERROR_CODES_H
#define ERROR_CODES_H

// 错误代码宏定义

#ifdef __cplusplus
extern "C" {
#endif

// 通用错误代码
#define SUCCESS                     0       // 成功
#define ERROR                       -1      // 错误
#define ERROR_GENERAL               -1      // 通用错误
#define ERROR_INVALID_PARAMETER     -2      // 无效参数
#define ERROR_MEMORY_ALLOCATION     -3      // 内存分配失败
#define ERROR_DEVICE_NOT_FOUND      -4      // 设备未找到
#define ERROR_DEVICE_BUSY           -5      // 设备忙
#define ERROR_DEVICE_ERROR          -6      // 设备错误
// CAN 相关错误代码
#define ERROR_CAN_INIT              -10     // CAN 初始化失败
#define ERROR_CAN_READ              -11     // CAN 读取失败
#define ERROR_CAN_WRITE             -12     // CAN 写入失败
#define ERROR_CAN_CLOSE             -13     // CAN 关闭失败

// 管道相关错误代码
#define ERROR_PIPE_CREATE           -20     // 管道创建失败
#define ERROR_PIPE_OPEN             -21     // 管道打开失败
#define ERROR_PIPE_READ             -22     // 管道读取失败
#define ERROR_PIPE_WRITE            -23     // 管道写入失败

// 扩展模块相关错误代码
#define ERROR_BLADE_NOT_FOUND       -30     // 扩展模块未找到
#define ERROR_BLADE_LIMIT_REACHED   -31     // 扩展模块数量达到上限
#define ERROR_BLADE_INVALID_TYPE    -32     // 扩展模块类型无效
#define ERROR_BLADE_INIT            -33     // 扩展模块初始化失败

// 配置相关错误代码
#define ERROR_CONFIG_LOAD           -40     // 配置加载失败
#define ERROR_CONFIG_PARSE          -41     // 配置解析失败
#define ERROR_CONFIG_INVALID        -42     // 配置无效

// 状态文件相关错误代码
#define ERROR_STATUS_FILE_CREATE    -50     // 状态文件创建失败
#define ERROR_STATUS_FILE_WRITE     -51     // 状态文件写入失败
#define ERROR_STATUS_FILE_CLOSE     -52     // 状态文件关闭失败

#define ERROR_SHM_ATTACH            -60     // 共享内存 attach 失败
#define ERROR_SHM_DETACH            -61     // 共享内存 detach 失败
#define ERROR_SHM_CREATE            -62     // 创建共享内存失败
#define ERROR_SHM_OPEN              -63     // 打开共享内存失败
#define ERROR_SHM_UNLINK            -64     // 删除共享内存失败
#define ERROR_SHM_LOCK              -65     // 锁定共享内存失败
#define ERROR_SHM_UNLOCK            -66     // 解锁共享内存失败
#define ERROR_SHM_CLOSE             -67     // 关闭共享内存失败
#define ERROR_SHM_READ              -68     // 读取共享内存失败
#define ERROR_SHM_WRITE             -69     // 写入共享内存失败
#define ERROR_SHM_INVALID           -70     // 无效共享内存
#define ERROR_SHM_NOT_FOUND         -71     // 共享内存未找到
#define ERROR_SHM_INVALID_SIZE      -72     // 无效共享内存大小
#define ERROR_SHM_INVALID_NAME      -73     // 无效共享内存名称


#ifdef __cplusplus
}
#endif

#endif // ERROR_CODES_H