#include "communication_task.h"

#include "bsp_uart.h"
#include "cmsis_os.h"
#include "communication.h"
#include "robot_param.h"
#include "dual_yaw_can.h"
#include "CAN_communication.h"

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
#include "chassis_omni.h"
#include "referee.h"
#endif

#if INCLUDE_uxTaskGetStackHighWaterMark
uint32_t communication_high_water;
#endif

// 任务相关时间
#define COMMUNICATION_TASK_INIT_TIME 100
#define COMMUNICATION_TASK_TIME_MS 2

#define BOARD_COMMUNICATION_TASK_INIT_TIME 100
#define BOARD_COMMUNICATION_TASK_TIME_MS 2

#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
/* 收集下板（底盘）各类运行状态，合并为一组标志位，并通过板间链路暂存待发送。 */
static void PublishBoardStatus(void)
{
    BoardControlStatus_t value = {0};        /* 待发布的控制状态（下板 → 上板） */
    RC_ctrl_t rc = {0};                      /* 遥控器数据快照 */
    ChassisStatus_t chassis_status = {0};    /* 底盘状态快照 */

    /* 遥控器有数据则标记遥控器在线 */
    if (RC_ReadSnapshot(&rc)) value.flags |= BOARD_RC_ONLINE;
    /* Pitch 由 v2 协议保留，此处有意不控制。 */
    if (ChassisReadStatus(&chassis_status)) {
        /* 底盘完成初始化 */
        if (chassis_status.initialized) value.flags |= BOARD_CHASSIS_INITIALIZED;
        /* 底盘已解锁：标记已武装并切换到正常模式 */
        if (chassis_status.armed) {
            value.flags |= BOARD_CHASSIS_ARMED;
            value.mode = BOARD_MODE_NORMAL;
        }
    }
    /* 裁判系统未离线则标记裁判系统在线 */
    if (!GetRefereeOffline()) value.flags |= BOARD_REFEREE_ONLINE;
    /* 裁判系统允许云台供电 */
    if (GetRefereeGimbalPowerAllowed()) value.flags |= BOARD_GIMBAL_POWER_ALLOWED;
    /* 暂存到板间链路发送缓冲区，由 board_communication_task 周期打包发送 */
    BoardLinkPublishStatus(&value);
}
#endif

void communication_task(void const * pvParameters)
{
    (void)pvParameters;
    Usart1Init();
    vTaskDelay(COMMUNICATION_TASK_INIT_TIME);
    while (1) {
        Uart2TaskLoop();
        vTaskDelay(COMMUNICATION_TASK_TIME_MS);

#if INCLUDE_uxTaskGetStackHighWaterMark
        communication_high_water = uxTaskGetStackHighWaterMark(NULL);
#endif
    }
}

void board_communication_task(void const * pvParameters)
{
    (void)pvParameters;
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
    uint32_t last_rc_send_ms = 0U;
#endif
    vTaskDelay(BOARD_COMMUNICATION_TASK_INIT_TIME);

    while (1) {
#if ROBOT_BOARD_ROLE == BOARD_ROLE_CHASSIS
        PublishBoardStatus();
#endif
        BoardLinkSendLoop();
#if ROBOT_BOARD_ROLE == BOARD_ROLE_GIMBAL
        const uint32_t now = HAL_GetTick();
        if ((uint32_t)(now - last_rc_send_ms) >= CHASSIS_BOARD_SEND_PERIOD_MS) {
            last_rc_send_ms = now;
            CanSendRcDataToBoard(CHASSIS_BOARD_CAN, CHASSIS_PEER_BOARD_ID, 0U);
            CanSendRcDataToBoard(CHASSIS_BOARD_CAN, CHASSIS_PEER_BOARD_ID, 1U);
        }
#endif
        vTaskDelay(BOARD_COMMUNICATION_TASK_TIME_MS);
    }
}