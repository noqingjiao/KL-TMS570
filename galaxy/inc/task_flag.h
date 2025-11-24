#ifndef TASK_FLAG_H
#define TASK_FLAG_H

#include <stdlib.h>
#include <stdio.h>
#include <stdint.h>

// 定义标志位
#define FLAG_TASK_1       (1 << 0)
#define FLAG_TASK_2       (1 << 1)
#define FLAG_TASK_3       (1 << 2)
#define FLAG_DATA_READY   (1 << 3)
#define FLAG_TIMEOUT      (1 << 4)
#define FLAG_ERROR        (1 << 5)
#define FLAG_SYSTEM_READY (1 << 6)
#define FLAG_BUTTON_PRESS (1 << 7)

// 外部声明全局标志位变量
extern volatile uint16_t g_task_flags;

// 基础宏定义
#define SET_FLAG(flag)           (g_task_flags |= (flag))
#define CLEAR_FLAG(flag)         (g_task_flags &= ~(flag))
#define CLEAR_ALL_FLAGS()        (g_task_flags = 0)
#define CHECK_FLAG(flag)         (g_task_flags & (flag))

// EXECUTE_IF_FLAG 宏定义
#if 0
#define EXECUTE_IF_FLAG(flag, func) \
    do { \
        if (CHECK_FLAG(flag)) { \
            CLEAR_FLAG(flag); \
            func(); \
        } \
    } while (0)
#else
#define EXECUTE_IF_FLAG(flag, func, ...) \
    do { \
        if (CHECK_FLAG(flag)) { \
            CLEAR_FLAG(flag); \
            func(__VA_ARGS__); \
        } \
    } while (0)
#endif

// 函数声明
void clear_all_flags(void);
uint16_t get_current_flags(void);
void process_flags(void);
void process_flags_with_macro(void); // 使用宏的版本

// 任务函数声明
void task_function_1(void);
void task_function_2(void);
void task_function_3(void);
void data_ready_handler(void);
void timeout_handler(void);
void error_handler(void);
void system_ready_handler(void);
void button_press_handler(void);

#endif // FLAG_HANDLER_H
