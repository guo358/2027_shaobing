#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

/* Dual-Yaw CAN board roles and IDs. Keep these values identical on both
 * firmwares, changing only ROBOT_BOARD_ROLE and swapping SELF/PEER IDs. */
/* 板角色枚举：用于区分本板是底盘下板还是云台上板 */
#define BOARD_ROLE_CHASSIS 0   /* 底盘（下板）角色 */
#define BOARD_ROLE_GIMBAL  1   /* 云台（上板）角色 */

/* 本板当前扮演的角色：底盘下板（负责执行大 Yaw 控制） */
#define ROBOT_BOARD_ROLE BOARD_ROLE_CHASSIS

/* 本板在 CAN 总线上的 ID */
#define BOARD_SELF_ID     2U

/* 对端板在 CAN 总线上的 ID */
#define BOARD_PEER_ID     3U

#endif /* BOARD_CONFIG_H */