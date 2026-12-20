/**
  ******************************************************************************
  * @file           : app.h
  * @brief          : 应用入口：初始化板级外设，创建全部任务
  ******************************************************************************
  */
#ifndef APP_H
#define APP_H

#ifdef __cplusplus
extern "C"
{
#endif

/**
  * @brief 在 CubeMX 生成的 startup_task 里调用（调度器已启动，中断已能正常进入）
  */
void app_start(void);

/* 致命故障：关加热、清软件输出并复位，禁止从栈损坏现场继续运行。 */
#ifdef __cplusplus
[[noreturn]] void app_fault_stop(void);
#else
_Noreturn void app_fault_stop(void);
#endif
extern const char *volatile app_fault_task_name;

#ifdef __cplusplus
}
#endif

#endif
