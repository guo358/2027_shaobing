#ifndef DUAL_YAW_CAN_H
#define DUAL_YAW_CAN_H

#include "board_config.h"
#include <stdbool.h>
#include <stdint.h>

/* 11-bit standard ID: 0x400 | type<<6 | target<<3 | index.
 * Every frame has DLC=8 and uses little-endian int16 values. */
#define DUAL_YAW_STATE_TYPE   4U
#define DUAL_YAW_COMMAND_TYPE 5U
#define DUAL_YAW_PERIOD_MS    10U
/* 板间帧有效期。2026-11-26 由 100 提到 250。
 *
 * TODO: 这是临时缓解，不是修复，有时仍然会“掉线”。
 * 现象：运行中 LED 由蓝变紫再变蓝，底盘短暂失能后又恢复。
 * 机理：上板只要 100ms 没发出状态帧，下板 BoardLinkPeerOnline() 判掉线
 *       → gimbal_yaw_double 的 debug.ready=false
 *       → GetGimbalInitJudgeReturn()=false
 *       → chassis_omni::ChassisSetMode 走 Lock(INITIALIZING)
 *       → armed 清零、LED 变紫、轮速输出清零；
 *       上板恢复后还需把摇杆扳回中位才能重新 arm，所以表现为"卡一下才恢复"。
 * 待查：上板为什么会出现 >100ms 的空档。候选：
 *       (1) CAN2 瞬时错误/仲裁冲突，hcan2 开了 AutoRetransmission，一次出错可能拖住
 *       (2) CAN2 板间线终端电阻或接线
 *       (3) 上板 CAN2_BOARD_COMMUNICATION 任务被更高优先级任务饿死
 * 治本方向：掉线只作废命令(BoardLinkGetNavigation 返回 false)，不要顺带把 armed 清零；
 *           否则每次瞬时丢帧都要人工扳摇杆回中才能恢复。 */
#define DUAL_YAW_TIMEOUT_MS   250U
#define DUAL_YAW_ANGLE_SCALE  10000.0f
#define DUAL_YAW_SPEED_SCALE  1000.0f
#define DUAL_YAW_RATE_SCALE   1000.0f
#define DUAL_YAW_WIRE_V2      0x80U

enum {
    BOARD_RC_ONLINE = 1U << 0,
    BOARD_CHASSIS_ARMED = 1U << 1,
    BOARD_REFEREE_ONLINE = 1U << 2,
    BOARD_GIMBAL_POWER_ALLOWED = 1U << 3,
    BOARD_CHASSIS_INITIALIZED = 1U << 4
};
enum { BOARD_MODE_DISABLED, BOARD_MODE_NORMAL, BOARD_MODE_SPIN };
enum {
    BIG_YAW_FEEDBACK_VALID = 1U << 0,
    BIG_YAW_MOTOR_ONLINE = 1U << 1,
    BIG_YAW_READY = 1U << 2
};
enum { BIG_YAW_REQUEST_HOLD, BIG_YAW_REQUEST_AIM, BIG_YAW_REQUEST_SCAN };

typedef struct {
    int16_t pitch_channel;
    uint8_t flags;
    uint8_t mode;
    uint8_t seq;
    uint32_t received_ms;
} BoardControlStatus_t;

typedef struct {
    float heading_rad;
    float relative_angle_rad;
    float platform_rate_rad_s;
    uint8_t flags;
    uint8_t seq;
    uint32_t sample_ms;
} BigYawFeedback_t;

typedef struct {
    float vx_m_s;
    float vy_m_s;
    float wz_rad_s;
    bool valid;
    uint8_t seq;
    uint32_t received_ms;
} BoardNavigation_t;

typedef struct {
    float heading_target_rad;
    uint8_t request;
    bool valid;
    uint8_t seq;
    uint32_t received_ms;
} BigYawCommand_t;

bool BoardLinkPackStatus(const BoardControlStatus_t *value, uint8_t data[8]);
bool BoardLinkPackFeedback(const BigYawFeedback_t *value, uint8_t data[8]);
bool BoardLinkPackNavigation(const BoardNavigation_t *value, uint8_t data[8]);
bool BoardLinkPackYawCommand(const BigYawCommand_t *value, uint8_t data[8]);
bool BoardLinkUnpackStatus(const uint8_t data[8], BoardControlStatus_t *value);
bool BoardLinkUnpackFeedback(const uint8_t data[8], BigYawFeedback_t *value);
bool BoardLinkUnpackNavigation(const uint8_t data[8], BoardNavigation_t *value);
bool BoardLinkUnpackYawCommand(const uint8_t data[8], BigYawCommand_t *value);

void BoardLinkPublishStatus(const BoardControlStatus_t *value);
void BoardLinkPublishBigYawFeedback(const BigYawFeedback_t *value);
void BoardLinkPublishNavigation(const BoardNavigation_t *value);
void BoardLinkPublishBigYawCommand(const BigYawCommand_t *value);
void BoardLinkSendLoop(void);
bool BoardLinkHandleRx(uint16_t std_id, const uint8_t data[8]);
bool BoardLinkGetStatus(BoardControlStatus_t *out);
bool BoardLinkGetBigYawFeedback(BigYawFeedback_t *out);
bool BoardLinkGetNavigation(BoardNavigation_t *out);
bool BoardLinkGetBigYawCommand(BigYawCommand_t *out);
bool BoardLinkPeerOnline(void);

#endif /* DUAL_YAW_CAN_H */
