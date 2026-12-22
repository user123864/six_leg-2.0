#pragma once

/**
 * 线程 CPU 亲和性 / 实时调度策略 工具
 *
 * 用于将 IMU 驱动相关的多个线程（主 ROS spin 线程、看门狗线程、
 * HotplugSerial 的 io_context worker 线程）绑定到同一个 CPU 核心，
 * 减少跨核迁移与缓存抖动，提升数据采集与发布的实时性。
 *
 * 设计原则：
 *   1) 默认行为不变：cpu_id < 0 表示不绑核；rt_priority <= 0 表示不修改调度策略。
 *   2) 失败仅警告，不让节点崩溃（无权限 / 无效 CPU 等情况下保持原有行为）。
 *   3) 同时提供 pthread_t 版本，便于在创建线程的"父侧"也能为其设置亲和性。
 */

#include <pthread.h>
#include <sched.h>
#include <unistd.h>
#include <errno.h>
#include <cstdio>
#include <cstring>
#include <thread>

namespace yesense
{

inline int get_online_cpu_num()
{
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    return (n > 0) ? static_cast<int>(n) : 1;
}

/**
 * @brief 将"当前线程"绑定到指定 CPU 核心。
 * @param cpu_id  目标核心编号；< 0 表示不绑核（直接返回 0）。
 * @param tag     用于日志的标签（线程名）。
 * @return 0 表示成功或被跳过；负值表示失败。
 */
inline int bind_current_thread_to_cpu(int cpu_id, const char *tag)
{
    if (cpu_id < 0)
        return 0;

    int cpu_num = get_online_cpu_num();
    if (cpu_id >= cpu_num)
    {
        fprintf(stderr,
                "[ThreadAffinity][%s] cpu_id=%d out of range, online_cpu=%d, skip.\n",
                tag ? tag : "?", cpu_id, cpu_num);
        return -1;
    }

    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_id, &set);
    int ret = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
    if (ret != 0)
    {
        fprintf(stderr,
                "[ThreadAffinity][%s] pthread_setaffinity_np failed: %s (cpu=%d)\n",
                tag ? tag : "?", std::strerror(ret), cpu_id);
        return -2;
    }

    fprintf(stdout,
            "[ThreadAffinity][%s] bound to CPU %d.\n",
            tag ? tag : "?", cpu_id);
    return 0;
}

/**
 * @brief 将"指定 pthread_t"绑定到指定 CPU 核心（用于父线程为子线程设置）。
 */
inline int bind_pthread_to_cpu(pthread_t handle, int cpu_id, const char *tag)
{
    if (cpu_id < 0)
        return 0;

    int cpu_num = get_online_cpu_num();
    if (cpu_id >= cpu_num)
    {
        fprintf(stderr,
                "[ThreadAffinity][%s] cpu_id=%d out of range, online_cpu=%d, skip.\n",
                tag ? tag : "?", cpu_id, cpu_num);
        return -1;
    }

    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(cpu_id, &set);
    int ret = pthread_setaffinity_np(handle, sizeof(set), &set);
    if (ret != 0)
    {
        fprintf(stderr,
                "[ThreadAffinity][%s] pthread_setaffinity_np failed: %s (cpu=%d)\n",
                tag ? tag : "?", std::strerror(ret), cpu_id);
        return -2;
    }

    fprintf(stdout,
            "[ThreadAffinity][%s] bound to CPU %d.\n",
            tag ? tag : "?", cpu_id);
    return 0;
}

/**
 * @brief 给"当前线程"设置 SCHED_FIFO 实时优先级（需要 CAP_SYS_NICE / root，
 *        或在 /etc/security/limits.conf 中放开 rtprio 限制）。
 * @param priority  实时优先级，1..99；<=0 表示不修改。
 * @param tag       日志标签。
 */
inline int set_current_thread_realtime(int priority, const char *tag)
{
    if (priority <= 0)
        return 0;

    if (priority > 99)
        priority = 99;

    struct sched_param param;
    std::memset(&param, 0, sizeof(param));
    param.sched_priority = priority;

    int ret = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param);
    if (ret != 0)
    {
        fprintf(stderr,
                "[ThreadAffinity][%s] set SCHED_FIFO prio=%d failed: %s "
                "(need CAP_SYS_NICE or higher rtprio limit)\n",
                tag ? tag : "?", priority, std::strerror(ret));
        return -1;
    }

    fprintf(stdout,
            "[ThreadAffinity][%s] SCHED_FIFO priority set to %d.\n",
            tag ? tag : "?", priority);
    return 0;
}

/**
 * @brief 一站式：当前线程绑核 + 设置实时优先级。
 */
inline void apply_realtime_affinity(int cpu_id, int rt_priority, const char *tag)
{
    bind_current_thread_to_cpu(cpu_id, tag);
    set_current_thread_realtime(rt_priority, tag);
}

} // namespace yesense
