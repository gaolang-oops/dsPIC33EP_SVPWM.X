/*
 * motor_params.h
 *
 * 电机参数表 —— "换一台电机要改的数"集中于此，为将来电机型号变体做准备。
 *
 * 收录：电机本体参数 + 与电机/负载强相关的启动参数。
 * 不收录（各有归属，不要搬进来）：
 *   - 板级参数：PWM 频率、占空比满量程 MC_DUTY_FULLSCALE 等 -> mc_services.h / BSP
 *   - 控制策略：速度范围 MC_SPEED_MIN/MAX_UQ16、调制角超前 SPWM_ANGLE_LEAD_Q16、
 *               故障阈值 MC_OC_* -> 各自模块
 *   - 派生量：如 HALL_DT_MAX_SPEED_TICKS -> 留在使用处，由本表 + 时钟参数编译期派生
 *
 * 依赖方向：叶子头文件，仅依赖 <stdint.h> 与 brad16.h（同为叶子），任何层都可包含。
 */

#ifndef MOTOR_PARAMS_H
#define MOTOR_PARAMS_H

#include <stdint.h>
#include "brad16.h"     /* BRAD16_DEG：霍尔角度表的度数 -> brad16 换算 */

/* ---- 电机本体 ---- */
#define MOTOR_POLE_PAIRS            2u      /* 极对数 p：电角度 = 机械角 × p，电频率 = rpm × p / 60 */
#define MOTOR_MAX_MECH_RPM          4000u   /* 最高机械转速；Hall dt 限幅 HALL_DT_MAX_SPEED_TICKS 由此推出 */

/* ---- 霍尔安装/接线 -> 转子电角度（扇区进入沿）----
 * 数组按 Hall 组合值索引：bit2=U(IC1) bit1=V(IC2) bit0=W(IC3)，下标 0~7。
 * 霍尔电气安装角距决定哪些组合非法：120° -> 000/111(下标 0、7)，表项落在 30°+k·60°；
 *                              60° -> 010/101(下标 2、5)。
 * 非法态只由下面 INIT 宏里 (invalid) 的位置表达，hall_speed_fdbk 的故障检测
 * 据此查表，不另行硬编码。
 *   正转: 5[210°] -> 4[270°] -> 6[330°] -> 2[30°] -> 3[90°] -> 1[150°]
 *   反转: 1[210°] -> 3[150°] -> 2[90°] -> 6[30°] -> 4[330°] -> 5[270°]
 *     （反转进入同一态时转子在扇区上边界 = 正转进入沿 + 60°）
 * 手写度数、独立舍入、不派生。初始化器宏带一个 invalid 参数，由使用方注入
 * 自己的非法态哨兵（hall_speed_fdbk.c 传 HALL_ANGLE_INVALID）；本表不定义哨兵。 */
#define MOTOR_HALL_SPACING_DEG      120u    /* 霍尔电气角距。电机规格记录，代码以 INIT 宏为准 */
#define MOTOR_HALL_ANGLE_FWD_INIT(invalid) { (invalid),                 \
    BRAD16_DEG(150), BRAD16_DEG(30),  BRAD16_DEG(90),  BRAD16_DEG(270), \
    BRAD16_DEG(210), BRAD16_DEG(330), (invalid) }
#define MOTOR_HALL_ANGLE_REV_INIT(invalid) { (invalid),                 \
    BRAD16_DEG(210), BRAD16_DEG(90),  BRAD16_DEG(150), BRAD16_DEG(330), \
    BRAD16_DEG(270), BRAD16_DEG(30),  (invalid) }

/* ---- 启动参数（电机 + 负载相关）---- */
/* SPWM 启动保持（READY->STARTUP）：固定低 duty 让转子加速、反电动势建立，
 * 时间到再进 RUNNING 按旋钮目标继续缓变。
 *   duty 500 / 3500 ≈ 14.3% 满量程 ≈ 3.4V 相电压。 */
#define MOTOR_STARTUP_DUTY          500U
#define MOTOR_STARTUP_MS            500U

#endif /* MOTOR_PARAMS_H */
