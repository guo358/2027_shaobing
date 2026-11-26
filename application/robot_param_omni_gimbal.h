/**
  * @file       robot_param_omni_gimbal.h
  * @brief      全向轮哨兵/步兵上板（云台：灵足Pitch + 6020小Yaw + 摩擦轮拨弹盘发射机构）参数配置文件
  */

#ifndef INCLUDED_ROBOT_PARAM_H
#define INCLUDED_ROBOT_PARAM_H
#include "robot_typedef.h"

#define CHASSIS_TYPE CHASSIS_NONE                       // 上板不直接控制底盘电机
#define GIMBAL_TYPE GIMBAL_DOUBLE_YAW                    // 上板小Yaw+Pitch + 下板大Yaw联动
#define GIMBAL_YAW_DOUBLE_ENABLE 0                       // 关闭下板专用大Yaw控制器
#define SHOOT_TYPE SHOOT_FRIC_TRIGGER                    // 双摩擦轮(C620) + 拨弹盘(C610)
#define CONTROL_TYPE GIMBAL_ONLY                         // 仅控制云台侧设备
#ifndef PC_LINK_ENABLE
#define PC_LINK_ENABLE 0                                 // 暂时关闭MiniPC USB接收，仅保留遥控器链路
#endif
#ifndef PC_AIM_ENABLE
#define PC_AIM_ENABLE 0                                  // 双Yaw直接使用目标XYZ平面解算
#endif
#define MECHANICAL_ARM_TYPE MECHANICAL_ARM_NONE          // 选择机械臂类型
#define __GYRO_BIAS_YAW 0.003096855f                     // 陀螺仪yaw零飘，单位rad/s(需实测标定)

/*-------------------- Chassis (上板运动学与遥控映射参考参数) --------------------*/
#define WHEEL_RADIUS (0.073f)
#define WHEEL_CENTER_DISTANCE (0.22f)

#define CHASSIS_CAN (1)
#define CHASSIS_STDID (0x200)

#define SUP_CAP_ENABLE 0
#define SUP_CAP_CAN 1U
#define SUP_CAP_COMMAND_PERIOD_MS 20U
#define SUP_CAP_FEEDBACK_TIMEOUT_MS 100U
#define SUP_CAP_DEFAULT_POWER_LIMIT 37U
#define SUP_CAP_DEFAULT_ENERGY_BUFFER 50U
#define SUP_CAP_TX_FAILURE_LIMIT 3U

#define CHASSIS_POWER_LIMIT_ENABLE 0
#define REFEREE_COMM_ENABLE 0
#define REFEREE_POWER_LIMIT_ENABLE 0

//云台跟随角度环PID参数（上板解算底盘跟随角速度时使用）
#define KP_CHASSIS_FOLLOW_GIMBAL (9.0f)
#define KI_CHASSIS_FOLLOW_GIMBAL (0.0f)
#define KD_CHASSIS_FOLLOW_GIMBAL (0.3f)
#define MAX_IOUT_CHASSIS_FOLLOW_GIMBAL (0.0f)
#define MAX_OUT_CHASSIS_FOLLOW_GIMBAL (9.0f)

/* 遥控映射：右拨杆下=底盘不跟随、中=底盘跟随、上=小陀螺；
 * 左拨杆下=发射机构失能、中=发射机构使能。左摇杆平移量由上板
 * 按小Yaw坐标系旋转到底盘坐标系后，通过CAN2下发。 */
#define CHASSIS_RC_DEADLINE (30.0f)
#define CHASSIS_RC_MAX_RANGE (660.0f)
#define CHASSIS_RC_MAX_SPEED (2.0f)      // m/s
#define CHASSIS_RC_MAX_VELOCITY (4.0f)   // rad/s，普通模式
#define CHASSIS_IMU_YAW_SIGN 1
#define CHASSIS_CONTROL_PERIOD_MS 2U
#define CHASSIS_CONTROL_MAX_GAP_MS 10U
#define CHASSIS_MODE_SWITCH_INDEX 0U
#define CHASSIS_LOCK_ON_WHEEL_OFFLINE 1
#define CHASSIS_DEBUG_FORCE_MODE 0
#define CHASSIS_CTRL_ROT_DEG (0.0f)

/* 当前固件运行在云台上板；CAN2板间帧发送给底盘下板。 */
#define __SELF_BOARD_ID C_BOARD_BALANCE_GIMBAL
#define CHASSIS_PEER_BOARD_ID C_BOARD_BALANCE_CHASSIS
#define __CONTROL_LINK_RC CL_RC_DIRECT
#define CHASSIS_BOARD_CAN 2U
#define CHASSIS_BOARD_SEND_PERIOD_MS 16U

/*-------------------- Gimbal --------------------*/
//云台电流发送参数
#define GIMBAL_CAN (1)
#define GIMBAL_STDID (0x1FF)

//gimbal_init-------------------------------
#define GIMBAL_INIT_TIME (uint32_t)1000

//mouse sensitivity ---------------------
#define MOUSE_SENSITIVITY (40000.0f)
//remote controller sensitivity ---------------------
#define REMOTE_CONTROLLER_SENSITIVITY (100000.0f)
#define REMOTE_CONTROLLER_MAX_DEADLINE (20.0f)
#define REMOTE_CONTROLLER_MIN_DEADLINE (-20.0f)
//motor parameters ---------------------
//电机id
#define GIMBAL_DIRECT_YAW_ID ((uint8_t)4)
#define GIMBAL_DIRECT_PITCH_ID ((uint8_t)4)

//电机can口
#define GIMBAL_DIRECT_YAW_CAN ((uint8_t)1)
#define GIMBAL_DIRECT_PITCH_CAN ((uint8_t)1)

//电机种类
#define GIMBAL_DIRECT_YAW_MOTOR_TYPE ((MotorType_e)DJI_M6020)
#define GIMBAL_DIRECT_PITCH_MOTOR_TYPE ((MotorType_e)LINGZU_MOTOR)

//旋转方向
#define GIMBAL_DIRECT_YAW_DIRECTION (1)
#define GIMBAL_DIRECT_PITCH_DIRECTION (1)

//减速比
#define GIMBAL_DIRECT_YAW_REDUCTION_RATIO (1)
#define GIMBAL_DIRECT_PITCH_REDUCTION_RATIO (1)

//电机运行模式
#define GIMBAL_DIRECT_YAW_MODE (DJI_VOLTAGE_MODE)
#define GIMBAL_DIRECT_PITCH_MODE (LINGZU_MODE_MOTION)

/* 灵足握手状态机的节拍，单位 ms。 */
#define PITCH_HANDSHAKE_STEP_MS   30U
#define PITCH_HANDSHAKE_RETRY_MS  500U
#define PITCH_HANDSHAKE_STEPS     4U

//physical parameters ---------------------
/* 实测Pitch电机机械端点：上限0.50042 rad、下限-0.39032 rad。
 * 以机械行程中点0.05505 rad为中心，两端各预留约0.020 rad安全余量。 */
#define GIMBAL_UPPER_LIMIT_PITCH (0.425f)
#define GIMBAL_LOWER_LIMIT_PITCH (-0.425f)

//电机角度中值设置
#define GIMBAL_DIRECT_PITCH_MID (0.05505f) //Pitch机械行程中点；安全范围约[-0.370, 0.480] rad
#define GIMBAL_DIRECT_YAW_MID  (-1.0410f)  //云台初始化正对齐的时候使用的yaw轴正中心量

//PID parameters ---------------------
//YAW ANGLE
#define KP_GIMBAL_YAW_ANGLE (20.00f)
#define KI_GIMBAL_YAW_ANGLE (0.003f)
#define KD_GIMBAL_YAW_ANGLE (0.35f)
#define MAX_IOUT_GIMBAL_YAW_ANGLE (0.05f)
#define MAX_OUT_GIMBAL_YAW_ANGLE (13.0f)
//VELOCITY:角速度
#define KP_GIMBAL_YAW_VELOCITY (20000.0f)
#define KI_GIMBAL_YAW_VELOCITY (1.0f)
#define KD_GIMBAL_YAW_VELOCITY (0.0f)
#define MAX_IOUT_GIMBAL_YAW_VELOCITY (7000.0f)
#define MAX_OUT_GIMBAL_YAW_VELOCITY (30000.0f)

/*-------------------- Double yaw --------------------*/
/* 上板GM6020小Yaw参数；大Yaw由CAN2对板控制。 */
#define DOUBLE_YAW_SMALL_CAN             1U
#define DOUBLE_YAW_SMALL_ID              4U
#define DOUBLE_YAW_SMALL_DIRECTION       1
#define DOUBLE_YAW_SMALL_MID_ECD         7661U
#define DOUBLE_YAW_SMALL_LIMIT_RAD       1.22173048f  // +/-70 deg
#define DOUBLE_YAW_CONTROL_PERIOD_MS     10U
#define DOUBLE_YAW_CONTROL_MAX_GAP_MS    30U
#define DOUBLE_YAW_STARTUP_MS            700U
/* 上板遥控器单机测试：0时不等待下板状态/大Yaw反馈，也不因下板掉线复位云台。
 * 联调双板前改回1，恢复完整的对板在线与READY联锁。 */
#define DOUBLE_YAW_REQUIRE_PEER          0
#define DOUBLE_YAW_BOARD_CAN             2U
#define DOUBLE_YAW_BOARD_TIMEOUT_MS      250U
#define DOUBLE_YAW_BOARD_SEND_PERIOD_MS  10U
#define DOUBLE_YAW_RC_SEND_PERIOD_MS     16U
#define DOUBLE_YAW_RC_CHANNEL            0U
#define DOUBLE_YAW_RC_DEADBAND           30.0f
#define DOUBLE_YAW_RC_MAX                660.0f
#define DOUBLE_YAW_RC_MAX_RATE           6.5f
#define DOUBLE_YAW_RC_MAX_LEAD_RAD       3.0f
#define DOUBLE_YAW_REFERENCE_SLEW        9.1f
#define DOUBLE_YAW_SPEED_MAX             7.8f
#define DOUBLE_YAW_ANGLE_KP              6.0f
#define DOUBLE_YAW_ANGLE_KI              0.0f
#define DOUBLE_YAW_ANGLE_KD              0.0f
#define DOUBLE_YAW_ANGLE_IOUT_MAX        0.55f
#define DOUBLE_YAW_SPEED_KP              3700.0f
#define DOUBLE_YAW_SPEED_KI              3.0f
#define DOUBLE_YAW_SPEED_KD              0.0f
#define DOUBLE_YAW_VOLTAGE_MAX           26000.0f
#define DOUBLE_YAW_SPEED_IOUT_MAX        2200.0f
#define DOUBLE_YAW_HOME_MAX_RATE         1.95f
#define DOUBLE_YAW_HOME_KP               6.0f
#define DOUBLE_YAW_HOME_TOLERANCE_RAD    0.052359878f
#define DOUBLE_YAW_HOME_STOP_SPEED       0.50f
#define DOUBLE_YAW_HOME_SETTLE_MS        50U
#define DOUBLE_YAW_HOME_TIMEOUT_MS       10000U
#define DOUBLE_YAW_IMU_YAW_SIGN          1.0f
#define DOUBLE_YAW_GYRO_VARIANCE         0.00001f
#define DOUBLE_YAW_BIAS_VARIANCE         0.000001f
#define DOUBLE_YAW_ENCODER_VARIANCE      0.000004f
/* 左摇杆速度在小Yaw坐标系表达：前为+X、左为+Y。 */
#define DOUBLE_YAW_CHASSIS_RC_MAX_SPEED  CHASSIS_RC_MAX_SPEED
#define DOUBLE_YAW_CHASSIS_FOLLOW_KP     KP_CHASSIS_FOLLOW_GIMBAL
#define DOUBLE_YAW_CHASSIS_FOLLOW_MAX_RATE CHASSIS_RC_MAX_VELOCITY
/* 小Yaw轴到MiniPC目标坐标原点的平面偏移，表达在MiniPC目标坐标系。 */
#define DOUBLE_YAW_PC_OFFSET_X_M         0.0f
#define DOUBLE_YAW_PC_OFFSET_Y_M         0.0f

/* Pitch：私有协议通信类型 0x01 五参数运控闭环。 */
#define GIMBAL_PITCH_MOTION_POS_REF   (0.08726646f) // rad，5 deg
#define GIMBAL_PITCH_MOTION_VEL_REF   (0.0f)        // rad/s
#define GIMBAL_PITCH_MOTION_KP        (25.0f)
#define GIMBAL_PITCH_MOTION_KD        (3.0f)
#define GIMBAL_PITCH_MOTION_TORQUE_FF (0.0f)        // N·m
#define DOUBLE_YAW_PITCH_REFERENCE_SLEW (1.5f)      // rad/s，Pitch电机位置指令限速
#define DOUBLE_YAW_PITCH_RC_CHANNEL      RC_CH_RIGHT_VERTICAL
#define DOUBLE_YAW_PITCH_RC_SIGN         (1.0f)
#define DOUBLE_YAW_PITCH_RC_MAX_RATE     (1.2f)      // rad/s，右摇杆满量程俯仰速度
#define DOUBLE_YAW_PITCH_IMU_KP          (1.0f)      // C板IMU位置外环：姿态误差->关节补偿
#define DOUBLE_YAW_PITCH_IMU_CORRECTION_MAX (0.20f)  // rad，单周期最大姿态补偿

/*-------------------- Shoot --------------------*/
//physical parameters ---------------------
#define FRIC_RADIUS 0.03f              // (m)摩擦轮半径
#define SHOOT_PI 3.14159265358979f
#define BULLET_NUM 8                   // 定义拨弹盘容纳弹丸个数
#define GUN_NUM 1                      // 定义枪管个数（一个枪管2个摩擦轮）
#define TRIGGER_REDUCTION_RATIO 1.0f   // M2006 输出轴到拨弹盘的外部传动比
#define TRIGGER_MOTOR_REDUCTION_RATIO 36.0f // M2006 内置减速比

/*MOTOR paramters --------------------*/

//电机种类
#define TRIGGER_MOTOR_TYPE ((MotorType_e)DJI_M2006)
#define FRIC_MOTOR_TYPE ((MotorType_e)DJI_M3508)

//电机ID
#define TRIGGER_MOTOR_ID 3
#define FRIC_MOTOR_R_ID 1
#define FRIC_MOTOR_L_ID 2

//电机can口
#define TRIGGER_MOTOR_CAN 1
#define FRIC_MOTOR_R_CAN 1
#define FRIC_MOTOR_L_CAN 1

//电机std_id
#define STD_ID 0x200
//单环拨弹速度
#define TRIGGER_SPEED               (800.0f)
#define SHOOT_DEFAULT_FREQUENCY     (TRIGGER_SPEED * BULLET_NUM * TRIGGER_REDUCTION_RATIO / (2.0f * SHOOT_PI * TRIGGER_MOTOR_REDUCTION_RATIO))
//摩擦轮速度
#define FRIC_R_SPEED                  (100.0f)
#define FRIC_L_SPEED                  (-100.0f)
#define FRIC_SPEED_LIMIT            (200.0f)

/*ECD parameters------------*/
//电机反馈码盘值范围
#define HALF_ECD_RANGE              4096
#define ECD_RANGE                   8191

//电机rpm 变化成 旋转速度的比例
#define MOTOR_RPM_TO_SPEED          0.00290888208665721596153948461415f
#define MOTOR_ECD_TO_ANGLE          0.000021305288720633905968306772076277f
#define FULL_COUNT                  18

/*BLOCK&REVERSE parameters------------*/

//初版   看门狗防堵转
#define BLOCK_TRIGGER_SPEED         5.0f
#define BLOCK_TIME                  1000
#define REVERSE_TIME                1250
#define REVERSE_SPEED               (-20.0f) 

/*MIT parameters ---------------------*/

#define TRIGGER_SPEED_MIT_KD (0.0f)  //  (none)

/*PID parameters ---------------------*/

//拨弹轮电机PID速度环
#define TRIGGER_SPEED_PID_KP (280.0f)
#define TRIGGER_SPEED_PID_KI (0.3f)
#define TRIGGER_SPEED_PID_KD (0.5f)

#define TRIGGER_SPEED_PID_MAX_OUT (10000.0f)
#define TRIGGER_SPEED_PID_MAX_IOUT (1000.0f)

//拨弹轮电机PID角度环
#define TRIGGER_ANGEL_PID_KP (300.0f)
#define TRIGGER_ANGEL_PID_KI (0.5f)
#define TRIGGER_ANGEL_PID_KD (0.05f)

#define TRIGGER_ANGEL_PID_MAX_OUT (800.0f)
#define TRIGGER_ANGEL_PID_MAX_IOUT (300.0f)

//摩擦轮电机PID
#define FRIC_SPEED_PID_KP (651.0f)
#define FIRC_SPEED_PID_KI (0.08f)
#define FRIC_SPEED_PID_KD (4.3f)

#define FRIC_PID_MAX_OUT (16000.0f)
#define FRIC_PID_MAX_IOUT (1100.0f)

#define SHOOT_HEAT_REMAIN_VALUE     70

#endif /* INCLUDED_ROBOT_PARAM_H */
