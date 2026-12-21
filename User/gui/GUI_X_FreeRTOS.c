#include "GUI.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* ==========================================================================
 * emWin 与 FreeRTOS 的接口（OS 版 STemWin 库需要这些函数）
 *   GUI_X_GetTime / GUI_X_Delay   : 时间基准用 FreeRTOS 的 Tick（1ms）
 *   GUI_X_Lock / GUI_X_Unlock     : 互斥量，保护 emWin 内部全局数据
 *   GUI_X_InitOS                  : 创建互斥量和事件信号量
 *
 * 注意：原 STemWin 例程里的 vSemaphoreCreateBinary 在 FreeRTOS V11 已删除，
 *       这里改成 xSemaphoreCreateBinary()，返回句柄的方式。
 * ========================================================================== */

static SemaphoreHandle_t s_gui_mutex = NULL;
static SemaphoreHandle_t s_gui_event = NULL;

int GUI_X_GetTime(void)
{
    return (int)xTaskGetTickCount();
}

void GUI_X_Delay(int ms)
{
    if (ms > 0)
    {
        vTaskDelay(pdMS_TO_TICKS(ms));
    }
}

void GUI_X_Init(void)
{
}

void GUI_X_ExecIdle(void)
{
    GUI_X_Delay(1);
}

void GUI_X_InitOS(void)
{
    if (s_gui_mutex == NULL)
    {
        s_gui_mutex = xSemaphoreCreateMutex();
    }
    if (s_gui_event == NULL)
    {
        s_gui_event = xSemaphoreCreateBinary();
    }
}

void GUI_X_Lock(void)
{
    if (s_gui_mutex == NULL)
    {
        GUI_X_InitOS();
    }
    (void)xSemaphoreTake(s_gui_mutex, portMAX_DELAY);
}

void GUI_X_Unlock(void)
{
    (void)xSemaphoreGive(s_gui_mutex);
}

U32 GUI_X_GetTaskId(void)
{
    return (U32)xTaskGetCurrentTaskHandle();
}

void GUI_X_WaitEvent(void)
{
    (void)xSemaphoreTake(s_gui_event, portMAX_DELAY);
}

void GUI_X_SignalEvent(void)
{
    (void)xSemaphoreGive(s_gui_event);
}

/* 日志输出：Release 版本留空即可 */
void GUI_X_Log(const char *s)       { (void)s; }
void GUI_X_Warn(const char *s)      { (void)s; }
void GUI_X_ErrorOut(const char *s)  { (void)s; }