#include "shared_memory.h"
#include <stdio.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/ipc.h>
#include <sys/shm.h>
#include <sys/sem.h>
#include <errno.h>
#include <string.h>

// 同一份源码默认供 daemon 使用，应用编译时启用客户端模式。
#ifndef SHM_CLIENT_MODE
#define SHM_CLIENT_MODE 0
#endif

#if SHM_CLIENT_MODE
#define SHM_SEM_FLAGS SEM_UNDO
#else
#define SHM_SEM_FLAGS 0
#endif

// 信号量操作
union semun
{
    int val;
    struct semid_ds *buf;
    unsigned short *array;
    struct seminfo *__buf;
};

// 信号量ID
static int sem_id = -1;

// 共享内存地址
static void *g_shm_addr = NULL;

// 共享内存文件描述符
static int g_shm_fd = -1;

// 初始化信号量
int init_semaphore()
{
#if SHM_CLIENT_MODE
    sem_id = semget(SEM_KEY, 1, 0666);
#else
    sem_id = semget(SEM_KEY, 1, IPC_CREAT | 0666);
#endif
    if (sem_id < 0)
    {
#if SHM_CLIENT_MODE
        perror("semget (start BladeDaemon first)");
        return ERROR_SHM_OPEN;
#else
        perror("semget");
        return ERROR_SHM_CREATE;
#endif
    }

#if !SHM_CLIENT_MODE
    // 初始化信号量值为1（互斥锁）
    union semun arg;
    arg.val = 1;
    if (semctl(sem_id, 0, SETVAL, arg) < 0)
    {
        perror("semctl");
        semctl(sem_id, 0, IPC_RMID);
        return ERROR_SHM_CREATE;
    }
#endif

    return SUCCESS;
}

// P操作（等待信号量）
int semaphore_p()
{
    struct sembuf sb;
    sb.sem_num = 0;
    sb.sem_op = -1;
    sb.sem_flg = SHM_SEM_FLAGS;
    return semop(sem_id, &sb, 1);
}

// V操作（释放信号量）
int semaphore_v()
{
    struct sembuf sb;
    sb.sem_num = 0;
    sb.sem_op = 1;
    sb.sem_flg = SHM_SEM_FLAGS;
    return semop(sem_id, &sb, 1);
}

// 清理信号量
void cleanup_semaphore()
{
#if !SHM_CLIENT_MODE
    if (sem_id >= 0)
    {
        semctl(sem_id, 0, IPC_RMID);
    }
#endif
    sem_id = -1;
}

// 加锁共享内存
int lock_shm()
{
    return semaphore_p();
}

// 解锁共享内存
int unlock_shm()
{
    return semaphore_v();
}

/**
 * @brief 获取共享内存地址
 * @return 共享内存地址，失败返回NULL
 */
void *get_shared_memory_addr()
{
    return g_shm_addr;
}

// 初始化共享内存
int init_shared_memory(void)
{
#if !SHM_CLIENT_MODE
    uint8_t shared_memory_exist_flag = 0;
#endif

    if (g_shm_addr != NULL)
    {
        return SUCCESS;
    }

    // 初始化信号量
    int ret = init_semaphore();
    if (ret != SUCCESS)
    {
        return ret;
    }

#if SHM_CLIENT_MODE
    g_shm_fd = shmget(SHM_KEY, sizeof(shared_memory_data_t), 0666);
    if (g_shm_fd < 0)
    {
        perror("shmget (start BladeDaemon first and check shared memory size)");
        cleanup_semaphore();
        return ERROR_SHM_OPEN;
    }
#else
    // 创建共享内存段
    g_shm_fd = shmget(SHM_KEY, sizeof(shared_memory_data_t), IPC_CREAT | IPC_EXCL | 0666);
    if (g_shm_fd == -1)
    {
        if (errno != EEXIST)
        {
            perror("shmget");
            cleanup_semaphore();
            return ERROR_SHM_CREATE;
        }
        // 共享内存段已存在，尝试获取
        g_shm_fd = shmget(SHM_KEY, 0, 0666);
        if (g_shm_fd < 0)
        {
            perror("shmget");
            cleanup_semaphore();
            return ERROR_SHM_CREATE;
        }
        shared_memory_exist_flag = 1;
    }
#endif

    // 附加共享内存
    void *shm_addr = shmat(g_shm_fd, NULL, 0);
    if (shm_addr == (void *) -1)
    {
        perror("shmat");
#if !SHM_CLIENT_MODE
        shmctl(g_shm_fd, IPC_RMID, NULL);
#endif
        g_shm_fd = -1;
        cleanup_semaphore();
        return ERROR_SHM_ATTACH;
    }
    g_shm_addr = shm_addr;
#if !SHM_CLIENT_MODE
    if (shared_memory_exist_flag == 0)
    {
        // 初始化共享内存数据
        shared_memory_data_t *data = (shared_memory_data_t *)g_shm_addr;
        memset(data, 0, sizeof(shared_memory_data_t));
    }
#endif

    return SUCCESS;
}

// 关闭共享内存
void close_shared_memory(void)
{
    if (g_shm_addr != NULL)
    {
        shmdt(g_shm_addr);
        g_shm_addr = NULL;
    }
    if (g_shm_fd >= 0)
    {
#if !SHM_CLIENT_MODE
        shmctl(g_shm_fd, IPC_RMID, NULL);
#endif
        g_shm_fd = -1;
    }

    // 清理信号量
    cleanup_semaphore();
}
