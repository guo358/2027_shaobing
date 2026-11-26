# 双 F4 双 Yaw 职责与 CAN2 协议

## 10 ms 功能周期

上板（ID 3）是目标与坐标变换的唯一所有者：

1. 读取 MiniPC 目标/导航快照。
2. 读取下板大 Yaw 状态。
3. 读取本地小 Yaw 编码器。
4. 用 `DOUBLE_YAW_PC_OFFSET_X_M/Y_M` 做目标原点到小 Yaw 轴的平面偏移补偿。
5. 分配大小 Yaw 对地目标。
6. 执行小 Yaw 闭环。
7. 由 `heading_body = heading_big - relative_big` 求底盘对地航向，并将 MiniPC 的 G 系速度转换为 B 系速度。
8. 发布 B 系底盘速度和大 Yaw 对地角度；CAN2 通信任务负责实际发包。

下板（ID 2）只执行并反馈：

1. 接收 B 系底盘速度和大 Yaw 对地目标。
2. 执行底盘速度闭环。
3. 执行大 Yaw 位置/速度串级控制。
4. 更新状态并发送反馈。

下板不得再次旋转 `vx/vy`，也不解析 MiniPC USB。任一命令超过 100 ms 未更新时失效并清零。

## CAN2 线协议

CAN2 使用 1 Mbit/s、11 位标准数据帧、DLC=8：

`StdId = 0x400 | (type << 6) | (target_board << 3) | index`

多字节整数均为小端有符号 int16。角度比例 10000，线速度和角速度比例 1000。

| ID | 方向 | 内容 |
|---|---|---|
| `0x550` | 上板→下板 | `vx_B, vy_B, wz_B, valid, seq` |
| `0x551` | 上板→下板 | 大 Yaw 对地目标角、request、valid、seq |
| `0x518` | 下板→上板 | 板状态、模式、seq |
| `0x519` | 下板→上板 | 大 Yaw 对地角、相对底盘角、平台角速度、flags、seq |

发送周期 10 ms；接收端检查目标板号、格式、序号和 100 ms 时效。生产者只发布快照，CAN2 通信任务是唯一发送者。

## 坐标约定

- B 系：底盘前为 +X、左为 +Y、逆时针为 +wz。
- G 系：MiniPC 的地面/全局平面坐标，+wz 同样为逆时针。
- G→B：
  - `vx_B = cos(yaw_B) * vx_G + sin(yaw_B) * vy_G`
  - `vy_B = -sin(yaw_B) * vx_G + cos(yaw_B) * vy_G`
- MiniPC 目标 XYZ 的 X/Y 原点偏移必须实车标定；当前两个偏移参数默认为 0 m。

