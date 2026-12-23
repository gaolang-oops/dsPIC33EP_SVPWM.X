/*
 * MC_Fault.h
 *
 * 故障管理模块(motor 层)
 *
 * 职责:
 *   - 集中管理所有故障标志(过流/过压/欠压/过温)
 *   - Tier-1 过流检测:50us ADC ISR 回调,工程单位(mA)判定
 *
 * 依赖方向: MC_Fault -> mc_services -> BSP
 *   经 mc_services 读 ADC 数据
 *   过流回调由 MC_Fault_Init 经 mc_services 自注册到 50us tick
 *
 * 故障标志单向流(避免竞态):
 *   - ISR (ADC) 只写 (MC_SetFault)
 *   - 主循环 Tier-2 只读 (MC_HasAnyFault)
 *   - 全锁存策略:不清零不停机;清除途径见 MC_Fault_Init / MC_ClearAllFaults 说明
 *
 * 单位约定:
 *   - s16A = int16_t, 单位 mA(安培×1000),范围 ±32767 mA
 *   - 阈值用 mA 表达,便于台架标定(阈值 = 安培 × 1000)
 */

#ifndef MC_FAULT_H
#define MC_FAULT_H

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 故障类型位图（按位独立，可 OR 组合查询多重故障）
 * 数值取 2 的幂：便于 (flags & FAULT_X) 位测试与多故障并发记录。
 */
typedef enum {
    MC_FAULT_NONE          = 0,
    MC_FAULT_OVER_TEMP     = (1u << 0),   /* bit0 过温：MOS/环境温度超限；LED 常亮(0 次闪烁) */
    MC_FAULT_OVER_CURRENT  = (1u << 1),   /* bit1 过流：瞬时短路/堵转；LED 闪 1 次 */
    MC_FAULT_OVER_VOLTAGE  = (1u << 2),   /* bit2 过压：母线电压超限；LED 闪 2 次 */
    MC_FAULT_UNDER_VOLTAGE = (1u << 3),   /* bit3 欠压：母线电压过低；LED 闪 3 次 */
    MC_FAULT_OVERLOAD      = (1u << 4),   /* bit4 持续过载/堵转：电流长时间超额定；LED 闪 4 次 */
    MC_FAULT_HALL_INVALID  = (1u << 5),   /* bit5 霍尔非法状态(000/111)：三线卡死/供电丢失；LED 闪 5 次 */
    MC_FAULT_HALL_TIMEOUT  = (1u << 6),   /* bit6 霍尔信号丢失：运行中长时间无合法跳变；LED 闪 6 次 */

} MC_Fault_e;

/* ---- 控制现场上下文（motor 层发布，过流快照随身携带） ----
 * 分层约定：MC_Fault 不认识 motor_control 的枚举/静态变量，只保存一组
 * 中性数值字段；字段语义由发布方(motor_control)与打印方(main.c)约定。
 * 发布点：Motor_Tick50us 末尾（即"本拍输出"完成之后），50µs 一次。
 *   过流判定在同一个 ADC ISR 里先于 Motor_Tick50us 执行，因此快照拿到的是
 *   "产生当前这组电流的那一拍输出"所对应的现场，时间上正好对齐。
 * 并发：写者=ADC ISR；读者=同一 ADC ISR 内的 MC_OverCurrentCheck（顺序执行，
 *   无抢占），拷贝进 s_oc_snapshot 后由主循环在 IPL7 临界区内读取。
 */
typedef struct {
    uint8_t  state;          /* Motor_State_e 数值 */
    uint8_t  dir;            /* 期望方向 (HALL_Dir_e) */
    uint8_t  active_dir;     /* 观测器参考方向 (HALL_Dir_e) */
    uint8_t  hall;           /* Hall 状态 1~6 */
    uint8_t  meas_dir;       /* 实测方向 (HALL_Dir_e) */
    uint16_t target_duty;    /* 目标占空幅值 */
    uint16_t current_duty;   /* 当前占空幅值 */
    uint16_t rotor_angle16;  /* θr (brad16) */
    uint16_t mod_angle16;    /* θmod = θr ± 90° (brad16) */
    uint16_t edge_age_ms;    /* 距上次 Hall 沿 ms */
    uint16_t dt_ticks;       /* 60° 间隔 (T3CLK tick) */
    int32_t  step_q16;       /* 每 PWM 角增量 (16.16，含方向符号) */
} MC_Fault_Ctx_t;

/* 发布控制现场（50µs ISR 内调用，约 30 字节结构体拷贝）。 */
void MC_Fault_PublishContext(const MC_Fault_Ctx_t *ctx);

/* ---- 过流现场快照（只读） ----
 * 捕获点: MC_OverCurrentCheck() 内、驱动失能钩子与 MC_SetFault() 之前，
 *         保证电流/raw 是"跳闸前"的值。
 * 打印点: 主循环 Tier-3 (main.c 500ms 分支)，经 MC_Fault_SnapshotTake() 取一次。
 * 重新武装: 故障被清除后，下一次 OVER_CURRENT 上升沿重新捕获并覆盖旧快照。
 * 字段：tick_ms + over_mask + 三相/母线 mA 与 raw + 跳闸前最后一拍的控制现场。
 */
typedef struct {
    /* —— OC 触发瞬间，ADC ISR 内捕获 —— */
    uint16_t tick_ms;        /* 触发时刻 ms */
    uint16_t over_mask;      /* bit0=Ia bit1=Ib bit2=Ic bit3=Ibus */
    uint16_t raw_ia, raw_ib, raw_ic, raw_ibus;
    int16_t  ma_ia, ma_ib, ma_ic, ma_ibus;
    MC_Fault_Ctx_t ctx;      /* 跳闸前最后一拍的控制现场 */
} MC_Fault_Snapshot_t;

/* 模块初始化：清标志（冷启动干净态）+ 经 mc_services 注册 50us 过流回调。
 * 调用时机：由 Motor_Init 统一编排（顺序：BSP_ADC_Int_Register 之后、GlobalEnable 之前）。
 *           "之后"是推荐而非硬性，因为 s_cb50us 静态初始化为 NULL，任何时刻注册都安全。 */
void MC_Fault_Init(void);

/* ---- 驱动失能钩子（依赖倒置） ----
 * MC_Fault 不应反向依赖 motor_control / spwm。
 * 由 Motor_Init 注入一个失能回调（内部即 Drive_Enable(false)），
 * 过流 ISR 在置故障前调用它，立即清驱动闸门 + PWM_AllOff。
 * 回调要求：无阻塞、只写闸门/Override 寄存器（可在 ISR 上下文执行）。
 * hook=NULL 为防御分支：未注入时仅置故障；正常运行前必须由 Motor_Init 注入。 */
typedef void (*MC_Fault_DriveOffHook_t)(void);
void MC_Fault_SetDriveOffHook(MC_Fault_DriveOffHook_t hook);

/* 取一份未打印的过流快照：有则拷贝到 *out 并清 pending，返回 true。
 * 仅在主循环上下文调用；内部短临界区，与 ADC ISR 并发安全。 */
bool MC_Fault_SnapshotTake(MC_Fault_Snapshot_t *out);

/* ---- 标志位管理（全锁存策略） ----
 * 置位：ISR（MC_OverCurrentCheck）写。
 * 读取：Motor_Tick（1ms 主循环）调 MC_HasAnyFault。
 * 清除：仅 MC_Fault_Init（冷启动）或外部命令（如 UART 协议"清故障"帧）。
 *       状态机 STOPPED 不再自动清零 —— 避免持续短路时的反复重启打嗝烧 MOS。
 * MC_SetFault/MC_ClearFault 含读-改-写，已用 SET_AND_SAVE_CPU_IPL(7) 关中断
 * 临界区保护（主循环/ADC ISR 上下文均安全）；
 * MC_ClearAllFaults/HasAnyFault/GetFault 为纯 store/load，16 位原子无需保护。 */
void       MC_SetFault(MC_Fault_e f);
void       MC_ClearFault(MC_Fault_e f);
void       MC_ClearAllFaults(void);
bool       MC_HasAnyFault(void);
MC_Fault_e MC_GetFault(void);

/* Tier-1 过流检测回调(50us ADC ISR 内执行)。
 * 由 MC_Fault_Init 自注册,不应被其它代码直接调用。
 * 逻辑: 四路电流双向偏差判定,超限则:
 *   ① 调 DriveOff 钩子              ISR 内立即硬关 PWM + 清驱动闸门(响应 ≤50us)
 *   ② MC_SetFault(OVER_CURRENT)     置标志,状态机 FAULT 态接管后续(锁存/拒绝重启)
 * 响应延迟要求 μs 级(过流 1ms 足以烧 MOS),故不等 1ms 状态机。
 * 与调制输出并发安全:Override 终态都是关断。 */
void MC_OverCurrentCheck(void);

/* L2 慢保护:母线电压检查(1ms 状态机层调用,非 ISR)。
 * 判定: flt_vbus > OV_THRESHOLD_MV -> OVER_VOLTAGE;
 *       flt_vbus < UV_THRESHOLD_MV -> UNDER_VOLTAGE。
 * 动作: 仅 MC_SetFault;关断交状态机 FAULT 态(本拍置标志,下拍关 PWM,延迟 <1ms)。
 *       母线电容钳位,电压变化 10ms+,ms 级响应足够,不需 ISR 抢 μs 级。 */
void MC_Fault_CheckVoltage(void);

/* L2 慢保护:持续过载/堵转检查(1ms 状态机层调用,非 ISR)。
 * 判定: Ibus 经一阶 IIR 低通(τ≈128ms)后 > OVERLOAD_THRESHOLD_MA -> OVERLOAD。
 * 动作: 仅 MC_SetFault;交状态机 FAULT 态接管(ms 级响应,发热是慢过程)。
 * 与 Tier-1 过流(瞬时短路,μs 级)互补:堵转时电流可能始终不超瞬时阈值,却持续发热烧 MOS
 */
void MC_Fault_CheckOverload(void);

/* L2 慢保护:霍尔非法态检查(1ms 状态机层调用,非 ISR)。
 * 判定: !HALL_IsSignalValid() -> HALL_INVALID。
 * 数据源: 本模块直接读取 hall_speed_fdbk 的信号健康度(Hall ISR 只对 000/111
 *   做连续确认计数,是否置故障由本模块决定),调用方无需传入任何数据。
 * 不做状态门控: STARTUP/RUNNING 带驱动旋转,READY 缓停后转子可能惰行,
 *   任何状态都可能出现非法霍尔,故每拍无条件调用。
 * 动作: 仅 MC_SetFault;交状态机 FAULT 态接管。
 * 与 HALL_TIMEOUT 互补: 本项捕获三线卡死/断线,后者捕获运行中信号丢失/堵转。
 * 恢复语义: 不锁存,每拍重判；清故障后若信号仍非法会在 1ms 内重新置位。 */
void MC_Fault_CheckHallInvalid(void);

/* L2 慢保护:霍尔信号丢失检查(1ms 状态机层调用,非 ISR)。
 * 判定: HALL_MsSinceLastEdge() > HALL_TIMEOUT_MS -> HALL_TIMEOUT。
 * 数据源: 本模块直接读取 hall_speed_fdbk 的边沿时戳。
 * 调用契约: 仅在 MOTOR_STATE_RUNNING 时调用(由 Motor_Tick 在调用点门控)。
 *   其余状态 Hall 无边沿属正常,不得调用。门控依据是状态机自己的状态,
 *   属于控制策略,故留在 Motor_Tick,不让 MC_Fault 反向依赖 motor_control。
 * 动作: 仅 MC_SetFault;交状态机 FAULT 态接管(ms 级响应,信号丢失是慢过程)。 */
void MC_Fault_CheckHallTimeout(void);

#ifdef __cplusplus
}
#endif

#endif /* MC_FAULT_H */
