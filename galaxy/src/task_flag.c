#include <stdio.h>
#include "task_flag.h"
#include "sci_printf.h"
// 定义全局标志位变量
volatile uint16_t g_task_flags = 0;

// 清除所有标志位
void clear_all_flags(void) 
{
    CLEAR_ALL_FLAGS();
    printf("All flags cleared.\n");
}

// 获取当前所有标志位状态
uint16_t get_current_flags(void) 
{
    return g_task_flags;
}

// 使用传统方式处理所有标志位
void process_flags(void) 
{
    if (CHECK_FLAG(FLAG_TASK_1)) 
    {
        CLEAR_FLAG(FLAG_TASK_1);
        task_function_1();
    }
    
    if (CHECK_FLAG(FLAG_TASK_2)) 
    {
        CLEAR_FLAG(FLAG_TASK_2);
        task_function_2();
    }
    
    if (CHECK_FLAG(FLAG_TASK_3)) 
    {
        CLEAR_FLAG(FLAG_TASK_3);
        task_function_3();
    }
    
    if (CHECK_FLAG(FLAG_DATA_READY)) 
    {
        CLEAR_FLAG(FLAG_DATA_READY);
        data_ready_handler();
    }
    
    if (CHECK_FLAG(FLAG_TIMEOUT)) 
    {
        CLEAR_FLAG(FLAG_TIMEOUT);
        timeout_handler();
    }
    
    if (CHECK_FLAG(FLAG_ERROR)) 
    {
        CLEAR_FLAG(FLAG_ERROR);
        error_handler();
    }
    
    if (CHECK_FLAG(FLAG_SYSTEM_READY)) 
    {
        CLEAR_FLAG(FLAG_SYSTEM_READY);
        system_ready_handler();
    }
    
    if (CHECK_FLAG(FLAG_BUTTON_PRESS)) 
    {
        CLEAR_FLAG(FLAG_BUTTON_PRESS);
        button_press_handler();
    }
}

// 使用 EXECUTE_IF_FLAG 宏处理标志位
void process_flags_with_macro(void) 
{
    EXECUTE_IF_FLAG(FLAG_TASK_1, task_function_1);
    EXECUTE_IF_FLAG(FLAG_TASK_2, task_function_2);
    EXECUTE_IF_FLAG(FLAG_TASK_3, task_function_3);
    EXECUTE_IF_FLAG(FLAG_DATA_READY, data_ready_handler);
    EXECUTE_IF_FLAG(FLAG_TIMEOUT, timeout_handler);
    EXECUTE_IF_FLAG(FLAG_ERROR, error_handler);
    EXECUTE_IF_FLAG(FLAG_SYSTEM_READY, system_ready_handler);
    EXECUTE_IF_FLAG(FLAG_BUTTON_PRESS, button_press_handler);
}
#if 0
// 任务函数实现
void task_function_1(void) 
{
    sci_printf("Task 1 executed.\n");
}

void task_function_2(void) 
{
    sci_printf("Task 2 executed.\n");
}

void task_function_3(void) 
{
    sci_printf("Task 3 executed.\n");
}

void data_ready_handler(void) 
{
    sci_printf("Data ready handled.\n");
}

void timeout_handler(void) 
{
    sci_printf("Timeout handled.\n");
}

void error_handler(void) 
{
    sci_printf("Error handled.\n");
}

void system_ready_handler(void) 
{
    sci_printf("System ready handled.\n");
}

void button_press_handler(void) 
{
    sci_printf("Button press handled.\n");
}
#endif
