/**
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
  * @file       gimbal_virtual.c/h
  * @brief      虚拟云台缓冲器。
  * @note       对外发送函数缓冲接口，在选择GIMBAL_NONE时启用
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     2025-03-04      Harry_Wong      1. 初始化项目，填写对外函数
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2024 Polarbear****************************
*/
#include"gimbal_virtual.h"
#if (GIMBAL_TYPE == GIMBAL_NONE)
#include "communication.h"


/* ---------------- GetGimbalDeltaYawMid -------------------- */

/**
 * @brief          (rad) 获取yaw轴和中值的差值
 * @param[in]      none
 * @retval         float
 */
float GetGimbalDeltaYawMid(void)
{
#if __VIRTUAL_GIMBAL_FROM == VG_FROM_UART2
  return GetUartGimbalYawMotorPos();
#else
  return 0.0f ;
#endif 
}

/* ---------------- GetGimbalInitJudgeReturn -------------------- */

/**
 * @brief          对外宣称自己是否继续校准
 * @param[in]      none
 * @retval         bool 解释是否需要继续初始化
 */
bool GetGimbalInitJudgeReturn(void)
{
#if __SELF_BOARD_ID == C_BOARD_BALANCE_CHASSIS
  // return GetUartGimbalInitJudge();
  return false ;
#else
  /* 独立底盘调试模式：虚拟云台恒视为已初始化，避免底盘永久锁定 */
  return false ;
#endif
}

/* --------------------- CmdGimbalJointState ------------------- */

/**
 * @brief          返回云台的imu基准值
 * @param[in]      uint8_t 轴id
 * @retval         云台的基准值返回 （float)
 */
float CmdGimbalJointState(uint8_t axis)
{
  return 0.0f ;
}

#endif