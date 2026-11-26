#include "CAN_cmd_lingzu.h"

#include "bsp_can.h"
#include "string.h"
#include <math.h>

#define LINGZU_POSITION_MIN   (-LINGZU_POSITION_LIMIT)
#define LINGZU_POSITION_MAX   (LINGZU_POSITION_LIMIT)
#define LINGZU_VELOCITY_MIN   (-50.0f)
#define LINGZU_VELOCITY_MAX   (50.0f)
#define LINGZU_KP_MIN         (0.0f)
#define LINGZU_KP_MAX         (500.0f)
#define LINGZU_KD_MIN         (0.0f)
#define LINGZU_KD_MAX         (5.0f)
#define LINGZU_TORQUE_MIN     (-LINGZU_TORQUE_LIMIT)
#define LINGZU_TORQUE_MAX     (LINGZU_TORQUE_LIMIT)

/* 发送诊断（2026-11-26）：区分"根本没发出"和"发了但电机不回"。 */
volatile uint32_t LingzuTxOk;
volatile uint32_t LingzuTxBusy;
volatile uint32_t LingzuTxErr;

static hcan_t *get_hcan(const Motor_s *p_motor)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return NULL;
    if (p_motor->can == 1U) return &hcan1;
    if (p_motor->can == 2U) return &hcan2;
    return NULL;
}

static uint16_t pack_u16(float value, float low, float high)
{
    if (value <= low) return 0U;
    if (value >= high) return 65535U;
    return (uint16_t)(((value - low) * 65535.0f / (high - low)) + 0.5f);
}

static HAL_StatusTypeDef send_data(hcan_t *hcan, uint8_t motor_id, uint8_t type,
                                   uint16_t id_data, const uint8_t bytes[8])
{
    if (hcan == NULL || bytes == NULL || motor_id == 0U ||
        motor_id > LINGZU_NUM || type > 0x1FU)
        return HAL_ERROR;
    CanCtrlData_s packet = {0};
    packet.hcan = hcan;
    packet.tx_header.IDE = CAN_ID_EXT;
    packet.tx_header.RTR = CAN_RTR_DATA;
    packet.tx_header.DLC = 8U;
    packet.tx_header.ExtId =
        ((uint32_t)type << 24) | ((uint32_t)id_data << 8) | motor_id;
    memcpy(packet.tx_data, bytes, sizeof(packet.tx_data));
    const HAL_StatusTypeDef status = CAN_SendTxMessage(&packet);
    if (status == HAL_OK) LingzuTxOk++;
    else if (status == HAL_BUSY) LingzuTxBusy++;
    else LingzuTxErr++;
    return status;
}

static HAL_StatusTypeDef send_frame(const Motor_s *p_motor, uint8_t type,
                                    uint16_t id_data, const uint8_t bytes[8])
{
    return send_data(get_hcan(p_motor), p_motor == NULL ? 0U : p_motor->id,
                     type, id_data, bytes);
}

HAL_StatusTypeDef LingzuControl(Motor_s *p_motor, float torque, float position,
                                float velocity, float kp, float kd)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR ||
        !isfinite(torque) || !isfinite(position) || !isfinite(velocity) ||
        !isfinite(kp) || !isfinite(kd)) return HAL_ERROR;

    uint16_t values[4] = {
        pack_u16(position, LINGZU_POSITION_MIN, LINGZU_POSITION_MAX),
        pack_u16(velocity, LINGZU_VELOCITY_MIN, LINGZU_VELOCITY_MAX),
        pack_u16(kp, LINGZU_KP_MIN, LINGZU_KP_MAX),
        pack_u16(kd, LINGZU_KD_MIN, LINGZU_KD_MAX),
    };
    uint8_t bytes[8];
    for (unsigned i = 0; i < 4U; ++i) {
        bytes[2U * i] = (uint8_t)(values[i] >> 8);
        bytes[2U * i + 1U] = (uint8_t)values[i];
    }
    return send_frame(p_motor, 1U, pack_u16(torque, LINGZU_TORQUE_MIN, LINGZU_TORQUE_MAX), bytes);
}

HAL_StatusTypeDef LingzuMotionControl(Motor_s *p_motor, float kp, float kd)
{
    if (p_motor == NULL) return HAL_ERROR;
    return LingzuControl(p_motor, p_motor->set.tor, p_motor->set.pos,
                         p_motor->set.vel, kp, kd);
}

HAL_StatusTypeDef LingzuWriteParam(Motor_s *p_motor, uint16_t index, float value)
{
    uint32_t raw_value;
    if (!isfinite(value)) return HAL_ERROR;
    memcpy(&raw_value, &value, sizeof(raw_value));
    return LingzuWriteParamU32(p_motor, index, raw_value);
}

HAL_StatusTypeDef LingzuWriteParamU32(Motor_s *p_motor, uint16_t index, uint32_t value)
{
    const uint8_t bytes[8] = {(uint8_t)index, (uint8_t)(index >> 8), 0U, 0U,
        (uint8_t)value, (uint8_t)(value >> 8), (uint8_t)(value >> 16), (uint8_t)(value >> 24)};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 18U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuWriteParamU8(Motor_s *p_motor, uint16_t index, uint8_t value)
{
    uint8_t bytes[8] = {(uint8_t)index, (uint8_t)(index >> 8), 0U, 0U,
                        value, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 18U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSetMode(Motor_s *p_motor, uint8_t mode)
{
    HAL_StatusTypeDef status;
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    switch (mode) {
        case LINGZU_MODE_MOTION:
        case LINGZU_MODE_PP:
        case LINGZU_MODE_SPEED:
        case LINGZU_MODE_CURRENT:
        case LINGZU_MODE_CSP:
            status = LingzuWriteParamU8(p_motor, 0x7005U, mode);
            if (status == HAL_OK) p_motor->mode = mode;
            return status;
        default:
            return HAL_ERROR;
    }
}

HAL_StatusTypeDef LingzuEnable(Motor_s *p_motor)
{
    static const uint8_t bytes[8] = {0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 3U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSetActiveReport(Motor_s *p_motor, bool enable)
{
    const uint8_t bytes[8] = {1U, 2U, 3U, 4U, 5U, 6U, enable ? 1U : 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 24U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuEnableEl05Report(Motor_s *p_motor)
{
    const uint8_t bytes[8] = {1U, 2U, 3U, 4U, 5U, 6U, 1U, 8U};
    return send_frame(p_motor, 24U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSpeedControl(Motor_s *p_motor)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR || !isfinite(p_motor->set.vel))
        return HAL_ERROR;
    float speed = p_motor->set.vel;
    if (speed > LINGZU_SPEED_LIMIT) speed = LINGZU_SPEED_LIMIT;
    if (speed < -LINGZU_SPEED_LIMIT) speed = -LINGZU_SPEED_LIMIT;
    return LingzuWriteParam(p_motor, 0x700AU, speed);
}

/**
 * @brief  凌足电机电流(力矩)控制
 * @note   将 Motor_s::set.curr 写入凌足电机的电流寄存器(0x7006)，
 *         写入前会做合法性校验并限幅到 ±LINGZU_CURRENT_LIMIT
 * @param  p_motor 电机结构体指针
 * @return HAL_OK 成功；HAL_ERROR 参数非法或非凌足电机
 */
HAL_StatusTypeDef LingzuCurrentControl(Motor_s *p_motor)
{
    // 参数校验：空指针、非凌足电机、电流值非法(NaN/Inf)时直接返回错误
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR || !isfinite(p_motor->set.curr))
        return HAL_ERROR;

    // 取出设定电流并做限幅保护，防止超过电机允许电流
    float current = p_motor->set.curr;
    if (current > LINGZU_CURRENT_LIMIT) current = LINGZU_CURRENT_LIMIT;
    if (current < -LINGZU_CURRENT_LIMIT) current = -LINGZU_CURRENT_LIMIT;

    // 通过参数写入接口(0x7006)下发电流指令
    return LingzuWriteParam(p_motor, 0x7006U, current);
}

HAL_StatusTypeDef LingzuRequestFeedback(Motor_s *p_motor)
{
    const uint8_t bytes[8] = {0x19U, 0x70U, 0U, 0U, 0U, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 17U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuReadParam(Motor_s *p_motor, uint16_t index)
{
    uint8_t bytes[8] = {(uint8_t)index, (uint8_t)(index >> 8), 0U, 0U, 0U, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 17U, LINGZU_MASTER_ID, bytes);
}

HAL_StatusTypeDef LingzuSendTarget(Motor_s *p_motor, float kp, float kd)
{
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    switch (p_motor->mode) {
        case LINGZU_MODE_MOTION: return LingzuMotionControl(p_motor, kp, kd);
        case LINGZU_MODE_PP:
        case LINGZU_MODE_CSP: return LingzuRequestFeedback(p_motor);
        case LINGZU_MODE_SPEED: return LingzuSpeedControl(p_motor);
        case LINGZU_MODE_CURRENT: return LingzuCurrentControl(p_motor);
        default: return HAL_ERROR;
    }
}

HAL_StatusTypeDef LingzuStop(Motor_s *p_motor, bool clear_fault)
{
    uint8_t bytes[8] = {clear_fault ? 1U : 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U};
    if (p_motor == NULL || p_motor->type != LINGZU_MOTOR) return HAL_ERROR;
    return send_frame(p_motor, 4U, LINGZU_MASTER_ID, bytes);
}
