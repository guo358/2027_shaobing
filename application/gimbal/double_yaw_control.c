/**
 * @file double_yaw_control.c
 * @brief 双Yaw云台中上板控制器。
 *
 * 上板直连GM6020小Yaw和遥控器，从CAN2接收下板大Yaw姿态，
 * 将整机航向目标分配给大小Yaw。协议与dual_yaw_can一致。
 */

#include "double_yaw_control.h"

#include "robot_param.h"

#if GIMBAL_TYPE == GIMBAL_DOUBLE_YAW

#include <math.h>
#include <string.h>

#include "CAN_communication.h"
#include "CAN_cmd_dji.h"
#include "CAN_cmd_lingzu.h"
#include "CAN_receive.h"
#include "IMU.h"
#include "cmsis_os.h"
#include "dual_yaw_can.h"
#include "gimbal.h"
#include "motor.h"
#if PC_LINK_ENABLE
#include "pc_usb_link.h"
#endif
#include "pid.h"
#include "remote_control.h"
#include "bsp_log.h"

#define DOUBLE_YAW_PI 3.14159265358979323846f
#define DOUBLE_YAW_ECD_TO_RAD 0.000766990394f

/* 上板诊断日志：1 Hz 打印云台各子状态，用于上车前/上车后定位“为什么不动”。
 * 只读状态、不参与控制；上线稳定后把 DOUBLE_YAW_DIAG_LOG 置 0 即可全部消失。 */
#ifndef DOUBLE_YAW_DIAG_LOG
#define DOUBLE_YAW_DIAG_LOG 1
#endif

#if DOUBLE_YAW_DIAG_LOG
/* SEGGER_RTT_printf 不支持 %f，统一放大成整数打印。 */
#define DIAG_MRAD(v) ((long)((v) * 1000.0f))
#endif

enum {
    DOUBLE_YAW_BIG_VALID = 1U << 0,
    DOUBLE_YAW_BIG_ONLINE = 1U << 1,
    DOUBLE_YAW_BIG_READY = 1U << 2,
};

typedef enum {
    DOUBLE_YAW_HOME_WAIT,
    DOUBLE_YAW_HOME_CENTER,
    DOUBLE_YAW_HOME_READY,
    DOUBLE_YAW_HOME_ERROR,
} DoubleYawHomeState_e;

#if DOUBLE_YAW_DIAG_LOG
static const char *HomeStateName(DoubleYawHomeState_e s)
{
    switch (s) {
    case DOUBLE_YAW_HOME_WAIT:   return "WAIT";
    case DOUBLE_YAW_HOME_CENTER: return "CENTER";
    case DOUBLE_YAW_HOME_READY:  return "READY";
    case DOUBLE_YAW_HOME_ERROR:  return "ERROR";
    default:                     return "?";
    }
}
#endif

typedef struct {
    uint8_t flags;
    uint8_t mode;
    uint8_t seq;
    uint32_t received_ms;
    bool seen;
} DoubleYawBoardStatus_t;

typedef struct {
    float heading;
    float relative_angle;
    float platform_rate;
    uint8_t flags;
    uint8_t seq;
    uint32_t received_ms;
    bool seen;
} DoubleYawBigFeedback_t;

typedef struct {
    Motor_s motor;
    Motor_s pitch;
    pid_type_def angle_pid;
    pid_type_def speed_pid;
    RC_ctrl_t rc;
#if PC_LINK_ENABLE
    PcUsbSnapshot pc;
#endif

    float encoder_angle;
    float motor_speed;
    float estimated_angle;
    float estimated_rate;
    float gyro_bias;
    float p00;
    float p01;
    float p11;
    bool estimator_initialized;

    float manual_heading;
    float axis_target;
    float small_target;
    float held_small;
    float speed_feedforward;
    float output;
    bool waiting_for_range;
    bool active;
    bool was_active;
    bool was_auto_target;

    float pitch_joint_angle;
    float pitch_imu_angle;
    float pitch_imu_offset;
    float pitch_imu_target;
    float pitch_axis_target;
    bool pitch_reference_captured;
    bool pitch_active;
    /* 灵足握手状态机（2026-11-26）。
     * pitch_retry_ms:        上一步握手命令发出的时刻。
     * pitch_handshake_step:  0..PITCH_HANDSHAKE_STEPS，走完一轮后归零重来。 */
    uint32_t pitch_retry_ms;
    uint8_t pitch_handshake_step;

    DoubleYawHomeState_e home_state;
    uint32_t home_started_ms;
    uint32_t home_settled_ms;
    bool peer_seen;
    bool peer_was_online;

    DoubleYawBoardStatus_t status;
    DoubleYawBigFeedback_t feedback;
    bool rc_online;
    bool timing_ok;
    float dt;
    uint32_t now;
    uint32_t last_update_ms;

    float big_target;
    bool command_valid;
    BoardNavigation_t navigation;
} DoubleYawControl_t;

static DoubleYawControl_t double_yaw;

_Static_assert(DOUBLE_YAW_SMALL_ID >= 1U && DOUBLE_YAW_SMALL_ID <= 7U,
               "Double yaw GM6020 ID must be 1..7");
_Static_assert(DOUBLE_YAW_RC_CHANNEL < 5U, "Invalid double yaw RC channel");
_Static_assert(DOUBLE_YAW_REQUIRE_PEER == 0 || DOUBLE_YAW_REQUIRE_PEER == 1,
               "DOUBLE_YAW_REQUIRE_PEER must be 0 or 1");

static float WrapAngle(float value)
{
    if (!isfinite(value)) return 0.0f;
    return remainderf(value, 2.0f * DOUBLE_YAW_PI);
}

static float Clamp(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

static float RemoteAxis(uint8_t channel)
{
    float value = (float)double_yaw.rc.rc.ch[channel];
    if (fabsf(value) <= DOUBLE_YAW_RC_DEADBAND) return 0.0f;
    value += value > 0.0f ? -DOUBLE_YAW_RC_DEADBAND : DOUBLE_YAW_RC_DEADBAND;
    return Clamp(value / (DOUBLE_YAW_RC_MAX - DOUBLE_YAW_RC_DEADBAND), -1.0f, 1.0f);
}

static float PitchJointFromMotor(float motor_position)
{
    return GIMBAL_DIRECT_PITCH_DIRECTION *
        (motor_position - GIMBAL_DIRECT_PITCH_MID);
}

static float PitchMotorFromJoint(float joint_angle)
{
    const float joint = Clamp(
        joint_angle, GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
    return GIMBAL_DIRECT_PITCH_MID +
        GIMBAL_DIRECT_PITCH_DIRECTION * joint;
}

static void ReadBoardSnapshots(void)
{
    BoardControlStatus_t status;
    BigYawFeedback_t feedback;
    memset(&double_yaw.status, 0, sizeof(double_yaw.status));
    memset(&double_yaw.feedback, 0, sizeof(double_yaw.feedback));
    if (BoardLinkGetStatus(&status)) {
        double_yaw.status.flags = status.flags;
        double_yaw.status.mode = status.mode;
        double_yaw.status.seq = status.seq;
        double_yaw.status.received_ms = status.received_ms;
        double_yaw.status.seen = true;
    }
    if (BoardLinkGetBigYawFeedback(&feedback)) {
        double_yaw.feedback.heading = feedback.heading_rad;
        double_yaw.feedback.relative_angle = feedback.relative_angle_rad;
        double_yaw.feedback.platform_rate = feedback.platform_rate_rad_s;
        double_yaw.feedback.flags = feedback.flags;
        double_yaw.feedback.seq = feedback.seq;
        double_yaw.feedback.received_ms = feedback.sample_ms;
        double_yaw.feedback.seen = true;
    }
}

static void EstimateSmallYaw(float relative_gyro_rate, bool gyro_valid)
{
    if (!double_yaw.estimator_initialized || !gyro_valid) {
        double_yaw.estimated_angle = double_yaw.encoder_angle;
        double_yaw.estimated_rate = double_yaw.motor_speed;
        double_yaw.gyro_bias = 0.0f;
        double_yaw.p00 = DOUBLE_YAW_ENCODER_VARIANCE;
        double_yaw.p01 = 0.0f;
        double_yaw.p11 = DOUBLE_YAW_BIAS_VARIANCE;
        double_yaw.estimator_initialized = gyro_valid;
        return;
    }

    const float dt = double_yaw.dt;
    double_yaw.estimated_angle = WrapAngle(
        double_yaw.estimated_angle + (relative_gyro_rate - double_yaw.gyro_bias) * dt);
    const float p00 = double_yaw.p00 + dt * (dt * double_yaw.p11 - 2.0f * double_yaw.p01) +
        DOUBLE_YAW_GYRO_VARIANCE * dt;
    const float p01 = double_yaw.p01 - dt * double_yaw.p11;
    const float p11 = double_yaw.p11 + DOUBLE_YAW_BIAS_VARIANCE * dt;
    const float innovation_variance = p00 + DOUBLE_YAW_ENCODER_VARIANCE;
    const float k0 = p00 / innovation_variance;
    const float k1 = p01 / innovation_variance;
    const float innovation = WrapAngle(double_yaw.encoder_angle - double_yaw.estimated_angle);
    double_yaw.estimated_angle = WrapAngle(double_yaw.estimated_angle + k0 * innovation);
    double_yaw.gyro_bias += k1 * innovation;
    double_yaw.estimated_rate = relative_gyro_rate - double_yaw.gyro_bias;
    double_yaw.p00 = (1.0f - k0) * p00;
    double_yaw.p01 = (1.0f - k0) * p01;
    double_yaw.p11 = p11 - k1 * p01;
}

static float ManualAxis(void)
{
    return RemoteAxis(DOUBLE_YAW_RC_CHANNEL);
}

static void ResetControl(void)
{
    double_yaw.active = false;
    double_yaw.was_active = false;
    double_yaw.command_valid = false;
    double_yaw.waiting_for_range = false;
    double_yaw.output = 0.0f;
    double_yaw.speed_feedforward = 0.0f;
    double_yaw.axis_target = double_yaw.estimated_angle;
    PID_clear(&double_yaw.angle_pid);
    PID_clear(&double_yaw.speed_pid);
}

/**
 * @brief          握手状态机：一次只发一条命令，按官方 SDK 的 30ms 节奏推进
 * @note           为什么不能四条连发：CAN1 只有 3 个发送邮箱，
 *                 CAN_SendTxMessage 在邮箱满时直接返回 HAL_BUSY，
 *                 第四条（SetActiveReport）必然发不出去。
 *                 官方 SDK 的做法也是 disable → sleep(30ms) → set_mode
 *                 → sleep(30ms) → enable，逐条下发。
 */
static void PitchHandshakeStep(void)
{
    const uint32_t now = HAL_GetTick();

    if (double_yaw.pitch_handshake_step < PITCH_HANDSHAKE_STEPS) {
        if ((uint32_t)(now - double_yaw.pitch_retry_ms) < PITCH_HANDSHAKE_STEP_MS)
            return;
        switch (double_yaw.pitch_handshake_step) {
            case 0:
                /* 先清故障：带故障锁的电机对使能不应答，也就不回 Type 2 反馈。 */
                (void)LingzuStop(&double_yaw.pitch, true);
                break;
            case 1: (void)LingzuSetMode(&double_yaw.pitch, LINGZU_MODE_MOTION); break;
            case 2: (void)LingzuEnable(&double_yaw.pitch); break;
            default:
                /* 部分型号不支持主动上报；官方 SDK 也不依赖它，
                 * 反馈由 Type 1/3/4/6 自动应答。发一次失败不影响后续。 */
                (void)LingzuSetActiveReport(&double_yaw.pitch, true);
                break;
        }
        double_yaw.pitch_handshake_step++;
        double_yaw.pitch_retry_ms = now;
        return;
    }

    /* 四步都发完仍未收到反馈：等一个较长间隔后从头再来。 */
    if ((uint32_t)(now - double_yaw.pitch_retry_ms) >= PITCH_HANDSHAKE_RETRY_MS) {
        double_yaw.pitch_handshake_step = 0;
        double_yaw.pitch_retry_ms = now;
    }
}

static void PitchRetryHandshake(void)
{
    PitchHandshakeStep();
}

void GimbalInit(void)
{
    memset(&double_yaw, 0, sizeof(double_yaw));
    const fp32 angle_pid[3] = {
        DOUBLE_YAW_ANGLE_KP, DOUBLE_YAW_ANGLE_KI, DOUBLE_YAW_ANGLE_KD};
    const fp32 speed_pid[3] = {
        DOUBLE_YAW_SPEED_KP, DOUBLE_YAW_SPEED_KI, DOUBLE_YAW_SPEED_KD};

    PID_init(&double_yaw.angle_pid, PID_POSITION, angle_pid,
             DOUBLE_YAW_SPEED_MAX, DOUBLE_YAW_ANGLE_IOUT_MAX);
    PID_init(&double_yaw.speed_pid, PID_POSITION, speed_pid,
             DOUBLE_YAW_VOLTAGE_MAX, DOUBLE_YAW_SPEED_IOUT_MAX);
    MotorInit(&double_yaw.motor, DOUBLE_YAW_SMALL_ID, DOUBLE_YAW_SMALL_CAN,
              DJI_M6020, DOUBLE_YAW_SMALL_DIRECTION, 1.0f, DJI_VOLTAGE_MODE);
    MotorInit(&double_yaw.pitch, GIMBAL_DIRECT_PITCH_ID, GIMBAL_DIRECT_PITCH_CAN,
              GIMBAL_DIRECT_PITCH_MOTOR_TYPE, GIMBAL_DIRECT_PITCH_DIRECTION,
              GIMBAL_DIRECT_PITCH_REDUCTION_RATIO, LINGZU_MODE_MOTION);

    /* 灵族通信类型0x01：电机内部执行五参数(MIT形式)位置/速度闭环。
     * 握手不在这里连发 —— 交给 GimbalSendCmd 里的 PitchHandshakeStep 逐条推进，
     * 因为 CAN1 只有 3 个发送邮箱，连发会被 HAL_BUSY 吃掉。
     * 这里只把状态机置到起点。 */
    double_yaw.pitch_handshake_step = 0;
    double_yaw.pitch_retry_ms = HAL_GetTick() - PITCH_HANDSHAKE_STEP_MS;

    double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
    double_yaw.last_update_ms = HAL_GetTick();
}

void GimbalSetMode(void)
{
    /* 双Yaw运行条件在Reference中由回零、遥控和对板状态共同判定。 */
}

/**
 * @brief          更新云台状态量（观测器）
 * @param[in]      none
 * @retval         none
 */
void GimbalObserver(void)
{
    /* 计算本次与上次调用的时间间隔，作为本周期积分/微分的时间步长 dt。 */
    const uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - double_yaw.last_update_ms;
    if (elapsed == 0U) elapsed = DOUBLE_YAW_CONTROL_PERIOD_MS;   // 同一 tick 内重复调用时用额定周期兜底
    double_yaw.last_update_ms = now;
    double_yaw.now = now;
    /* 链路时序是否健康：实际间隔是否在允许的最大间隔内。 */
    double_yaw.timing_ok = elapsed <= DOUBLE_YAW_CONTROL_MAX_GAP_MS;
    /* 时间步长钳位到合理范围，防止调度抖动或断流导致 dt 异常。 */
    double_yaw.dt = Clamp((float)elapsed * 0.001f, 0.0005f,
                          DOUBLE_YAW_CONTROL_MAX_GAP_MS * 0.001f);

    /* 1. 下板大Yaw反馈；2. 本地小Yaw编码器与C板IMU。 */
#if PC_LINK_ENABLE
    PcUsbRead(&double_yaw.pc);
#endif
    ReadBoardSnapshots();            // 读取下板大 Yaw 状态与反馈

    GetMotorMeasure(&double_yaw.motor);   // 本地小 Yaw(GM6020) 反馈
    GetMotorMeasure(&double_yaw.pitch);   // Pitch 灵族电机反馈
    /* 编码器 ecd 换算为小 Yaw 相对中位的关节角(rad)，并按方向归算。 */
    double_yaw.encoder_angle = WrapAngle(DOUBLE_YAW_SMALL_DIRECTION *
        ((float)double_yaw.motor.fdb.ecd - DOUBLE_YAW_SMALL_MID_ECD) *
        DOUBLE_YAW_ECD_TO_RAD);
    double_yaw.motor_speed = DOUBLE_YAW_SMALL_DIRECTION * double_yaw.motor.fdb.vel;
    if (double_yaw.motor.offline) double_yaw.estimator_initialized = false;  // 掉线则融合估计器需重新初始化

    /* 下板大 Yaw 在线时，用 IMU 角速度减去底盘平台角速度，得到小 Yaw 相对角速度。 */
    const bool feedback_ok = double_yaw.feedback.seen;
    const float relative_gyro_rate = DOUBLE_YAW_IMU_YAW_SIGN * GetImuVelocity(AX_YAW) -
        (feedback_ok ? double_yaw.feedback.platform_rate : 0.0f);
    /* 陀螺仪+编码器卡尔曼融合，估计小 Yaw 绝对角与角速度。 */
    EstimateSmallYaw(relative_gyro_rate, feedback_ok && !double_yaw.motor.offline);

    if (double_yaw.pitch.offline) {
        /* Pitch 掉线：撤销激活并清除目标锁存标记，待恢复后重新捕获。 */
        double_yaw.pitch_active = false;
        double_yaw.pitch_reference_captured = false;
    } else {
        /* 电机位置换算为 Pitch 关节角；C板IMU作为俯仰位置外环反馈。 */
        double_yaw.pitch_joint_angle = PitchJointFromMotor(double_yaw.pitch.fdb.pos);
        double_yaw.pitch_imu_angle = GetImuAngle(AX_PITCH);
        if (!isfinite(double_yaw.pitch_imu_angle)) {
            double_yaw.pitch_active = false;
            double_yaw.pitch_reference_captured = false;
        } else if (!double_yaw.pitch_reference_captured) {
            /* 首帧同时锁存IMU姿态和IMU-关节零偏，之后由右摇杆积分姿态目标。 */
            const float captured = Clamp(
                double_yaw.pitch_joint_angle,
                GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
            double_yaw.pitch_axis_target = captured;
            double_yaw.pitch_imu_offset = double_yaw.pitch_imu_angle - captured;
            double_yaw.pitch_imu_target = double_yaw.pitch_imu_angle;
            double_yaw.pitch_reference_captured = true;
        }
    }
}

#if PC_LINK_ENABLE
/* MiniPC链路重新启用时保留原目标解算入口。 */
static bool TargetHeadingFromPc(float *heading)
{
    if (heading == NULL || !double_yaw.pc.target_valid ||
        !double_yaw.feedback.seen) return false;

    const float x = double_yaw.pc.target.x + DOUBLE_YAW_PC_OFFSET_X_M;
    const float y = double_yaw.pc.target.y + DOUBLE_YAW_PC_OFFSET_Y_M;
    if (!isfinite(x) || !isfinite(y) || hypotf(x, y) < 0.01f) return false;

    const float terminal_heading = double_yaw.feedback.heading +
        double_yaw.estimated_angle;
    *heading = WrapAngle(terminal_heading + atan2f(y, x));
    return true;
}
#endif

static void UpdateRemoteNavigation(void)
{
    memset(&double_yaw.navigation, 0, sizeof(double_yaw.navigation));
    if (!double_yaw.rc_online || double_yaw.motor.offline || !double_yaw.timing_ok ||
        (DOUBLE_YAW_REQUIRE_PEER &&
         (!double_yaw.feedback.seen || !double_yaw.status.seen))) return;

    /* 左摇杆前后/左右始终表达在小Yaw坐标系；右摇杆只控制云台，
     * 不在导航帧中给底盘角速度。 */
    float vx_small = RemoteAxis(RC_CH_LEFT_VERTICAL) * DOUBLE_YAW_CHASSIS_RC_MAX_SPEED;
    float vy_small = -RemoteAxis(RC_CH_LEFT_HORIZONTAL) * DOUBLE_YAW_CHASSIS_RC_MAX_SPEED;
    const float length = hypotf(vx_small, vy_small);
    if (length > DOUBLE_YAW_CHASSIS_RC_MAX_SPEED) {
        vx_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / length;
        vy_small *= DOUBLE_YAW_CHASSIS_RC_MAX_SPEED / length;
    }

    const float small_yaw_to_body = WrapAngle(
        double_yaw.feedback.relative_angle + double_yaw.estimated_angle);
    const float c = cosf(small_yaw_to_body);
    const float s = sinf(small_yaw_to_body);
    double_yaw.navigation.vx_m_s = c * vx_small - s * vy_small;
    double_yaw.navigation.vy_m_s = s * vx_small + c * vy_small;
    /* 右拨杆中档时，底盘角速度追踪小Yaw朝向；下档保持底盘航向，
     * 上档由下板小陀螺模式覆盖该角速度。 */
    double_yaw.navigation.wz_rad_s =
        switch_is_mid(double_yaw.rc.rc.s[RC_SW_RIGHT]) ?
        Clamp(DOUBLE_YAW_CHASSIS_FOLLOW_KP * small_yaw_to_body,
              -DOUBLE_YAW_CHASSIS_FOLLOW_MAX_RATE,
              DOUBLE_YAW_CHASSIS_FOLLOW_MAX_RATE) : 0.0f;
    double_yaw.navigation.valid = true;
}

#if PC_LINK_ENABLE
static void PublishPcPose(void)
{
    if (!double_yaw.feedback.seen) return;
    PcState state = {
        .roll = GetImuAngle(AX_ROLL),
        .pitch = GetImuAngle(AX_PITCH),
        .yaw = WrapAngle(double_yaw.feedback.heading + double_yaw.estimated_angle),
    };
    if (double_yaw.pc.target_valid) {
        state.aim_x = double_yaw.pc.target.x;
        state.aim_y = double_yaw.pc.target.y;
        state.aim_z = double_yaw.pc.target.z;
    }
    PcUsbSetState(&state);
}
#endif

static void UpdatePitchReference(void)
{
    if (!double_yaw.pitch_reference_captured) {
        double_yaw.pitch_active = false;
        return;
    }

    double_yaw.pitch_active = double_yaw.rc_online &&
        !double_yaw.pitch.offline && double_yaw.timing_ok &&
        isfinite(double_yaw.pitch_imu_angle);
    if (!double_yaw.pitch_active) {
        /* 无力期间就地锁存，恢复时不会追赶旧姿态目标。 */
        double_yaw.pitch_axis_target = Clamp(
            double_yaw.pitch_joint_angle,
            GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
        double_yaw.pitch_imu_offset =
            double_yaw.pitch_imu_angle - double_yaw.pitch_joint_angle;
        double_yaw.pitch_imu_target = double_yaw.pitch_imu_angle;
        return;
    }

    const float pitch_rate = DOUBLE_YAW_PITCH_RC_SIGN *
        RemoteAxis(DOUBLE_YAW_PITCH_RC_CHANNEL) * DOUBLE_YAW_PITCH_RC_MAX_RATE;
    double_yaw.pitch_imu_target += pitch_rate * double_yaw.dt;
    double_yaw.pitch_imu_target = Clamp(
        double_yaw.pitch_imu_target,
        double_yaw.pitch_imu_offset + GIMBAL_LOWER_LIMIT_PITCH,
        double_yaw.pitch_imu_offset + GIMBAL_UPPER_LIMIT_PITCH);
}

static void UpdateHome(void)
{
    const bool board_ok = double_yaw.status.seen;
    const bool enabled = double_yaw.rc_online && !double_yaw.motor.offline &&
        double_yaw.timing_ok &&
        (!DOUBLE_YAW_REQUIRE_PEER || !double_yaw.peer_seen || board_ok);

    if (double_yaw.home_state == DOUBLE_YAW_HOME_READY ||
        double_yaw.home_state == DOUBLE_YAW_HOME_ERROR) return;
    if (!enabled) {
        double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
        return;
    }
    if (double_yaw.home_state == DOUBLE_YAW_HOME_WAIT) {
        double_yaw.home_state = DOUBLE_YAW_HOME_CENTER;
        double_yaw.home_started_ms = double_yaw.home_settled_ms = double_yaw.now;
    }
    if ((uint32_t)(double_yaw.now - double_yaw.home_started_ms) >= DOUBLE_YAW_HOME_TIMEOUT_MS) {
        double_yaw.home_state = DOUBLE_YAW_HOME_ERROR;
        double_yaw.output = 0.0f;
        return;
    }
    if (fabsf(double_yaw.encoder_angle) > DOUBLE_YAW_HOME_TOLERANCE_RAD ||
        fabsf(double_yaw.motor_speed) > DOUBLE_YAW_HOME_STOP_SPEED) {
        double_yaw.home_settled_ms = double_yaw.now;
    } else if ((uint32_t)(double_yaw.now - double_yaw.home_settled_ms) >=
               DOUBLE_YAW_HOME_SETTLE_MS) {
        double_yaw.home_state = DOUBLE_YAW_HOME_READY;
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.speed_pid);
    }
}

static void AllocateTargets(float target_heading)
{
    double_yaw.big_target = WrapAngle(target_heading);
    const float remaining = WrapAngle(target_heading - double_yaw.feedback.heading);
    if (fabsf(remaining) > DOUBLE_YAW_SMALL_LIMIT_RAD) {
        if (!double_yaw.waiting_for_range) double_yaw.held_small = double_yaw.estimated_angle;
        double_yaw.waiting_for_range = true;
        double_yaw.small_target = Clamp(double_yaw.held_small,
            -DOUBLE_YAW_SMALL_LIMIT_RAD, DOUBLE_YAW_SMALL_LIMIT_RAD);
        double_yaw.speed_feedforward = 0.0f;
    } else {
        double_yaw.waiting_for_range = false;
        double_yaw.small_target = remaining;
        double_yaw.speed_feedforward = -double_yaw.feedback.platform_rate;
    }
}

#if DOUBLE_YAW_DIAG_LOG
static void LogDiag(void)
{
    static uint32_t last_ms;
    static uint8_t printed;
    const uint32_t now = double_yaw.now;
    if (printed && (uint32_t)(now - last_ms) < 1000U) return;
    printed = 1;
    last_ms = now;

    LOGINFO(
        "[gimbal] rc=%u yaw_off=%u enc=%ld home=%s pitch_off=%u pitch=%ld "
        "pitch_cap=%u pitch_act=%u peer_seen=%u peer_now=%u nav=%u act=%u go=%u",
        (unsigned)double_yaw.rc_online,
        (unsigned)double_yaw.motor.offline,
        DIAG_MRAD(double_yaw.encoder_angle),
        HomeStateName(double_yaw.home_state),
        (unsigned)double_yaw.pitch.offline,
        DIAG_MRAD(double_yaw.pitch.fdb.pos),
        (unsigned)double_yaw.pitch_reference_captured,
        (unsigned)double_yaw.pitch_active,
        (unsigned)double_yaw.peer_seen,
        (unsigned)double_yaw.status.seen,
        (unsigned)double_yaw.navigation.valid,
        (unsigned)double_yaw.active,
        (unsigned)(double_yaw.home_state == DOUBLE_YAW_HOME_READY ? 1 : 0));

    LOGINFO("[lingzu] tx_ok=%lu tx_busy=%lu tx_err=%lu rx_tot=%lu rx_t2=%lu rx_mid=%lu last_id=%08lX",
        (unsigned long)LingzuTxOk, (unsigned long)LingzuTxBusy,
        (unsigned long)LingzuTxErr, (unsigned long)LingzuExtRxTotal,
        (unsigned long)LingzuExtRxType2, (unsigned long)LingzuExtRxMotorId,
        (unsigned long)LingzuLastExtId);

    LOGINFO("[pitch_angle] joint=%ld imu=%ld diff=%ld captured=%u",
        DIAG_MRAD(double_yaw.pitch_joint_angle),
        DIAG_MRAD(double_yaw.pitch_imu_angle),
        DIAG_MRAD(double_yaw.pitch_imu_angle - double_yaw.pitch_joint_angle),
        (unsigned)double_yaw.pitch_reference_captured);
}
#endif

void GimbalReference(void)
{
    double_yaw.rc_online = RC_ReadSnapshot(&double_yaw.rc);
#if DOUBLE_YAW_DIAG_LOG
    LogDiag();
#endif
    const bool board_ok = double_yaw.status.seen;
#if DOUBLE_YAW_REQUIRE_PEER
    if (board_ok) double_yaw.peer_seen = true;
    if (double_yaw.peer_was_online && !board_ok &&
        double_yaw.home_state != DOUBLE_YAW_HOME_ERROR) {
        double_yaw.home_state = DOUBLE_YAW_HOME_WAIT;
        ResetControl();
    }
    double_yaw.peer_was_online = board_ok;
#else
    /* 上板单机测试：忽略下板从未上线或运行中掉线，不复位回零与控制状态。 */
    (void)board_ok;
#endif
    UpdateRemoteNavigation();
#if PC_LINK_ENABLE
    PublishPcPose();
#endif
    UpdatePitchReference();

    UpdateHome();
    if (double_yaw.home_state != DOUBLE_YAW_HOME_READY) {
        double_yaw.command_valid = false;
        double_yaw.active = false;
        return;
    }
    double_yaw.active = double_yaw.rc_online && !double_yaw.motor.offline &&
        double_yaw.timing_ok &&
        (!DOUBLE_YAW_REQUIRE_PEER ||
         (board_ok && double_yaw.feedback.seen &&
          (double_yaw.feedback.flags & DOUBLE_YAW_BIG_READY)));
    if (!double_yaw.active) {
        ResetControl();
        return;
    }

    if (!double_yaw.was_active) {
        double_yaw.manual_heading = WrapAngle(
            double_yaw.feedback.heading + double_yaw.estimated_angle);
        double_yaw.axis_target = double_yaw.estimated_angle;
        double_yaw.waiting_for_range = false;
        PID_clear(&double_yaw.angle_pid);
        PID_clear(&double_yaw.speed_pid);
    }

#if PC_LINK_ENABLE
    float target_heading;
    if (TargetHeadingFromPc(&target_heading)) {
        /* 4. 偏移轴运动学；5. 大小Yaw目标分配。 */
        AllocateTargets(target_heading);
        double_yaw.was_auto_target = true;
    } else
#endif
    {
#if PC_LINK_ENABLE
        if (double_yaw.was_auto_target) {
            double_yaw.manual_heading = WrapAngle(
                double_yaw.feedback.heading + double_yaw.estimated_angle);
            double_yaw.was_auto_target = false;
        }
#endif
        float lead = WrapAngle(double_yaw.manual_heading - double_yaw.feedback.heading) +
            ManualAxis() * DOUBLE_YAW_RC_MAX_RATE * double_yaw.dt;
        lead = Clamp(lead, -DOUBLE_YAW_RC_MAX_LEAD_RAD, DOUBLE_YAW_RC_MAX_LEAD_RAD);
        double_yaw.manual_heading = WrapAngle(double_yaw.feedback.heading + lead);
        AllocateTargets(double_yaw.manual_heading);
    }
    double_yaw.command_valid = true;
    double_yaw.was_active = true;
}

/**
 * @brief          计算云台控制量（控制器）
 * @param[in]      none
 * @retval         none
 */
void GimbalConsole(void)
{
    if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER) {
        /* 回中态：按编码器角成比例给速度目标，速度环把轴带回中位。 */
        const float speed_target = Clamp(-DOUBLE_YAW_HOME_KP * double_yaw.encoder_angle,
            -DOUBLE_YAW_HOME_MAX_RATE, DOUBLE_YAW_HOME_MAX_RATE);
        double_yaw.output = PID_calc(
            &double_yaw.speed_pid, double_yaw.motor_speed, speed_target);
    } else if (double_yaw.active) {
        /* 激活态：axis_target 以限速斜坡逼近 small_target，再做位置环+速度环级联。 */
        const float max_step = DOUBLE_YAW_REFERENCE_SLEW * double_yaw.dt;
        const float target_error = double_yaw.small_target - double_yaw.axis_target;
        double_yaw.axis_target += Clamp(target_error, -max_step, max_step);   // 目标角限速平滑
        double_yaw.axis_target = Clamp(double_yaw.axis_target,
            -DOUBLE_YAW_SMALL_LIMIT_RAD, DOUBLE_YAW_SMALL_LIMIT_RAD);
        /* 位置环输出 + 底盘前馈角速度，合成速度环目标。 */
        float speed_target = PID_calc(&double_yaw.angle_pid,
            double_yaw.estimated_angle, double_yaw.axis_target) +
            double_yaw.speed_feedforward;
        speed_target = Clamp(speed_target, -DOUBLE_YAW_SPEED_MAX, DOUBLE_YAW_SPEED_MAX);
        double_yaw.output = PID_calc(
            &double_yaw.speed_pid, double_yaw.motor_speed, speed_target);
    } else {
        /* 未激活/回零未完成：输出清零并清除 PID 积分，避免重启时突跳。 */
        double_yaw.output = 0.0f;
        PID_clear(&double_yaw.angle_pid);
        PID_clear(&double_yaw.speed_pid);
    }

    /* 不依赖融合角的最后一道机械限位，仍允许向中位退回。 */
    if ((double_yaw.encoder_angle >= DOUBLE_YAW_SMALL_LIMIT_RAD && double_yaw.output > 0.0f) ||
        (double_yaw.encoder_angle <= -DOUBLE_YAW_SMALL_LIMIT_RAD && double_yaw.output < 0.0f)) {
        double_yaw.output = 0.0f;                    // 到达软限位且输出方向朝越界侧，则切断输出
        PID_clear(&double_yaw.speed_pid);
    }

    if (double_yaw.pitch_active) {
        /* C板IMU位置外环：把姿态误差换算成关节位置补偿；灵族电机内部
         * 位置环作为内环。底盘俯仰扰动不会改变锁存的IMU姿态目标。 */
        const float imu_error = double_yaw.pitch_imu_target - double_yaw.pitch_imu_angle;
        const float correction = Clamp(
            DOUBLE_YAW_PITCH_IMU_KP * imu_error,
            -DOUBLE_YAW_PITCH_IMU_CORRECTION_MAX,
            DOUBLE_YAW_PITCH_IMU_CORRECTION_MAX);
        const float compensated_joint = Clamp(
            double_yaw.pitch_joint_angle + correction,
            GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
        const float max_step = DOUBLE_YAW_PITCH_REFERENCE_SLEW * double_yaw.dt;
        const float error = compensated_joint - double_yaw.pitch_axis_target;
        double_yaw.pitch_axis_target += Clamp(error, -max_step, max_step);   // 目标角限速平滑
        double_yaw.pitch_axis_target = Clamp(
            double_yaw.pitch_axis_target,
            GIMBAL_LOWER_LIMIT_PITCH, GIMBAL_UPPER_LIMIT_PITCH);
        double_yaw.pitch.set.pos = PitchMotorFromJoint(double_yaw.pitch_axis_target);
        double_yaw.pitch.set.vel = GIMBAL_PITCH_MOTION_VEL_REF;
        double_yaw.pitch.set.tor = GIMBAL_PITCH_MOTION_TORQUE_FF;
    } else {
        /* Pitch 未激活：指令位=当前位、速度/力矩清零，仅保持位置不输出力矩。 */
        double_yaw.pitch.set.pos = double_yaw.pitch.fdb.pos;
        double_yaw.pitch.set.vel = 0.0f;
        double_yaw.pitch.set.tor = 0.0f;
    }
}

/**
 * @brief          下发云台控制量
 * @param[in]      none
 * @retval         none
 */
void GimbalSendCmd(void)
{
    /* 小 Yaw 使用 4 电机分组发送，先按 ID 定位到对应槽位写入电流指令。 */
    int16_t slots[4] = {0};
    slots[(DOUBLE_YAW_SMALL_ID - 1U) % 4U] =
        (int16_t)(DOUBLE_YAW_SMALL_DIRECTION * double_yaw.output);
    /* ID<=4 用 0x1FF(电调组1)，ID>4 用 0x2FF(电调组2)，一次性下发 4 槽电流。 */
    const HAL_StatusTypeDef motor_tx = CanCmdDjiMotorChecked(
        DOUBLE_YAW_SMALL_CAN, DOUBLE_YAW_SMALL_ID <= 4U ? 0x1FFU : 0x2FFU,
        slots[0], slots[1], slots[2], slots[3]);
    if (motor_tx != HAL_OK) {
        /* 小 Yaw 发送失败属于致命故障：回中态转错误态，并复位整条云台链路。 */
        if (double_yaw.home_state == DOUBLE_YAW_HOME_CENTER)
            double_yaw.home_state = DOUBLE_YAW_HOME_ERROR;
        ResetControl();
        double_yaw.command_valid = false;   // 撤销大 Yaw 目标指令
        double_yaw.navigation.valid = false; // 撤销导航速度发布
    }

    if (double_yaw.pitch.offline) {
        /* 未握手成功时补发 Disable/SetMode/Enable，并保持零增益零力矩，
         * 避免电机一使能就带着上电时的旧目标冲出去。 */
        PitchRetryHandshake();
        (void)LingzuControl(&double_yaw.pitch, 0.0f, double_yaw.pitch.fdb.pos,
                            0.0f, 0.0f, 0.0f);
    } else {
        /* Pitch 激活时下发 MIT 增益与力矩前馈，否则增益/力矩置 0（仅保位）。 */
        const float kp = double_yaw.pitch_active ? GIMBAL_PITCH_MOTION_KP : 0.0f;
        const float kd = double_yaw.pitch_active ? GIMBAL_PITCH_MOTION_KD : 0.0f;
        const float torque = double_yaw.pitch_active ? double_yaw.pitch.set.tor : 0.0f;
        if (LingzuControl(
                &double_yaw.pitch, torque, double_yaw.pitch.set.pos,
                double_yaw.pitch.set.vel, kp, kd) != HAL_OK) {
            /* Pitch发送失败只撤销Pitch输出，不拖停大小Yaw链路。 */
            double_yaw.pitch_active = false;
        }
    }

    /* 只发布控制快照；0x550/0x551编码、序号和实际CAN发送由通信任务负责。 */
    BoardLinkPublishNavigation(&double_yaw.navigation);   // 底盘系导航速度 → 下板
    const BigYawCommand_t command = {
        .heading_target_rad = double_yaw.command_valid ? double_yaw.big_target : 0.0f, // 指令无效时清零目标
        .request = BIG_YAW_REQUEST_AIM,
        .valid = double_yaw.command_valid,
    };
    BoardLinkPublishBigYawCommand(&command);   // 大 Yaw 目标航向快照 → 下板
}

float GetGimbalDeltaYawMid(void)
{
    return double_yaw.encoder_angle;
}

bool GetGimbalInitJudgeReturn(void)
{
    return double_yaw.home_state == DOUBLE_YAW_HOME_READY;
}

float CmdGimbalJointState(uint8_t axis)
{
    if (axis == AX_YAW) return double_yaw.estimated_angle;
    if (axis == AX_PITCH) return double_yaw.pitch_joint_angle;
    return 0.0f;
}

float GetGimbalPitchMotorPosition(void)
{
    return double_yaw.pitch.fdb.pos;
}

#endif  // GIMBAL_TYPE == GIMBAL_DOUBLE_YAW
