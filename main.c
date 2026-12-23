/**
  Generated main.c file from MPLAB Code Configurator

  @Company
    Microchip Technology Inc.

  @File Name
    main.c

  @Summary
    This is the generated main.c using PIC24 / dsPIC33 / PIC32MM MCUs.

  @Description
    This source file provides main entry point for system initialization and application code development.
    Generation Information :
        Product Revision  :  PIC24 / dsPIC33 / PIC32MM MCUs - 1.171.5
        Device            :  dsPIC33EP128MC506
    The generated drivers are tested against the following:
        Compiler          :  XC16 v2.10
        MPLAB 	          :  MPLAB X v6.05
 */

/*
    (c) 2020 Microchip Technology Inc. and its subsidiaries. You may use this
    software and any derivatives exclusively with Microchip products.

    THIS SOFTWARE IS SUPPLIED BY MICROCHIP "AS IS". NO WARRANTIES, WHETHER
    EXPRESS, IMPLIED, OR STATUTORY, APPLY TO THIS SOFTWARE, INCLUDING ANY IMPLIED
    WARRANTIES OF NON-INFRINGEMENT, MERCHANTABILITY, AND FITNESS FOR A
    PARTICULAR PURPOSE, OR ITS INTERACTION WITH MICROCHIP PRODUCTS, COMBINATION
    WITH ANY OTHER PRODUCTS, OR USE IN ANY APPLICATION.

    IN NO EVENT WILL MICROCHIP BE LIABLE FOR ANY INDIRECT, SPECIAL, PUNITIVE,
    INCIDENTAL OR CONSEQUENTIAL LOSS, DAMAGE, COST OR EXPENSE OF ANY KIND
    WHATSOEVER RELATED TO THE SOFTWARE, HOWEVER CAUSED, EVEN IF MICROCHIP HAS
    BEEN ADVISED OF THE POSSIBILITY OF THE DAMAGES FORESEEABLE. TO THE
    FULLEST EXTENT ALLOWED BY LAW, MICROCHIP'S TOTAL LIABILITY ON ALL CLAIMS IN
    ANY WAY RELATED TO THIS SOFTWARE WILL NOT EXCEED THE AMOUNT OF FEES, IF ANY,
    THAT YOU HAVE PAID DIRECTLY TO MICROCHIP FOR THIS SOFTWARE.

    MICROCHIP PROVIDES THIS SOFTWARE CONDITIONALLY UPON YOUR ACCEPTANCE OF THESE
    TERMS.
 */

/**
  Section: Included Files
 */
#include "mcc_generated_files/system.h"
#include "mcc_generated_files/interrupt_manager.h"
#include "mcc_generated_files/clock.h"

#include "Drivers/BSP/bsp_gpio.h"
#include "Drivers/BSP/bsp_adc.h"
#include "Drivers/BSP/bsp_freq.h"
#include "Drivers/BSP/bsp_ICx.h"
#include "Drivers/BSP/bsp_timer.h"
#include "Drivers/BSP/bsp_UartLframe.h"
#include "Drivers/BSP/delay.h"

#include "Drivers/Components/mcp4922.h"

#include "Middlewares/MotorControl/motor_control.h"
#include "Middlewares/MotorControl/pwm_common.h"
#include "Middlewares/MotorControl/hall_speed_fdbk.h"
#include "Middlewares/MotorControl/MC_Fault.h"
#include "Middlewares/MotorControl/mc_services.h"

#include "mc_protocol.h"
#include "mc_fault_indicator.h"
#include "mc_button.h"
#include "test.h"
#include "user_manager.h"

#include <stdio.h>
#include <assert.h>

/*
 * Main application
 */

/*
 * SelfCheck_Report 上电硬件/配置自检报告：
 * 频率检测 + 时钟源、中断优先级、PWM 派生体系、驱动模式配对。
 */
static void MAIN_SECTION SelfCheck_Report(void)
{
    /* 查看当前时钟源: 000=FRC, 011=PRI+PLL(外部晶振+PLL) */
    printf("Clock: COSC = %d%d%d\n",
           OSCCONbits.COSC2,
           OSCCONbits.COSC1,
           OSCCONbits.COSC0);
    printf("系统时钟 Fosc = %lu MHz\n", CLOCK_SystemFrequencyGet() / 1000000);
    printf("指令时钟 FCY = %lu MHz\n", CLOCK_InstructionFrequencyGet() / 1000000);

    /* 中断优先级自检报告(读实际 IPCx 寄存器值) */
    printf("[IRQ] AD1=%u  T3=%u\n",
           INT_PRIORITY_AD1, INT_PRIORITY_T3);
    printf("[IRQ] IC1=%u  IC2=%u  IC3=%u\n",
           INT_PRIORITY_IC1, INT_PRIORITY_IC2, INT_PRIORITY_IC3);
    printf("[IRQ] U2TX=%u  U2RX=%u	U2E=%u\n",
           INT_PRIORITY_U2TX, INT_PRIORITY_U2RX, INT_PRIORITY_U2E);

    /* 优先级相对关系校验(MCC GUI 配置兜底)：
     * dsPIC33 同优先级不嵌套，严格 >/< 才保证抢占关系。
     *   SPWM : AD1 最高(调制 tick 零抖动)，Hall 延迟由 IC 硬件时戳兜底
     *   T3(IC 捕获时基) 恒低于电机中断，不得反抢
     */
    VERIFY(INT_PRIORITY_AD1 > INT_PRIORITY_IC1);
    VERIFY(INT_PRIORITY_AD1 > INT_PRIORITY_IC2);
    VERIFY(INT_PRIORITY_AD1 > INT_PRIORITY_IC3);
    VERIFY(INT_PRIORITY_T3 < INT_PRIORITY_AD1);
    VERIFY(INT_PRIORITY_T3 < INT_PRIORITY_IC1);
    VERIFY(INT_PRIORITY_T3 < INT_PRIORITY_IC2);
    VERIFY(INT_PRIORITY_T3 < INT_PRIORITY_IC3);

    /* PWM 自检报告 */
    printf("[PWM] align = %s  CAM reg = %u\n",
           BSP_PWM_ALIGNMENT ? "Center-Aligned" : "Edge-Aligned",
           PWMCON1bits.CAM);
	VERIFY(BSP_PWM_ALIGNMENT == PWMCON1bits.CAM); /* bsp 模式 ↔ MCC CAM */

    printf("[PWM] PHASE1 reg = %u  derived = %u\n", PHASE1, BSP_PWM_PHASE_TICKS);
    /* PWM 频率母宏 vs MCC 写入的 PHASE1 寄存器对齐校验。
     * 若 MCC GUI 改了频率/PLL/预分频/对齐模式却忘了同步 bsp_freq.h，
     * 此处 VERIFY 死循环，调试器原地捕获，杜绝"占空比刻度/时基分频静默失准"。
     */
    VERIFY(PHASE1 == BSP_PWM_PHASE_TICKS);

    printf("[PWM] freq = %lu Hz    period = %u ticks (%lu us)\n",
           BSP_PWM_FREQUENCY_HZ, BSP_PWM_PERIOD_TICKS,
           (uint32_t)1000000UL / BSP_PWM_FREQUENCY_HZ);

    printf("[PWM] duty fullscale = %u  min = %u  max = %u\n",
           BSP_DUTY_FULLSCALE, BSP_DUTY_MIN, BSP_DUTY_MAX);

    /* 驱动方式自检: SPWM ↔ PWM 中心对齐。
     */
	printf("[MODE] drive = SPWM\n");
	VERIFY(BSP_PWM_ALIGNMENT == BSP_PWM_ALIGN_CENTER);

    /* IC 捕获时基静态报告：
     * T3CLK = Fcy/256 = 273437Hz -> 3657ns/tick。
     */
    {
        static const uint16_t t3div[4] = {1u, 8u, 64u, 256u};
        uint32_t fcy     = CLOCK_InstructionFrequencyGet();
        uint16_t div     = t3div[T3CONbits.TCKPS & 3u];
        uint32_t t3clk   = fcy / (uint32_t)div;
        uint32_t tick_ns = 1000000000UL / t3clk;

        printf("[IC] T3CLK = %lu Hz, tick = %lu ns (%lu.%03lu us)\n",
               (unsigned long)t3clk, (unsigned long)tick_ns,
               (unsigned long)(tick_ns / 1000UL),
               (unsigned long)(tick_ns % 1000UL));
    }

    /* Hall 每 PWM 角度增量常数 K = (65536/6)*(Fcy/(256*Fpwm))
     * 当前配置（Fcy=70MHz、Fpwm=20kHz、T3 1:256）应为 149333。 */
    printf("[HALL] step K = %lu\n", (unsigned long)HALL_GetStepK());
}

/*
 * Motor_Status_Report —— 电机状态快照（Tier-3，500ms 慢节拍内分频后约 5s 一次）
 *
 * 打印字段含义（按输出顺序）：
 *   state : Motor_State_e 数值：0=STOPPED 1=FAULT 2=BOOTSTRAP 3=CHARGING
 *           4=READY 5=STARTUP 6=RUNNING
 *   dir   : 期望方向 s_direction（FWD/REV），不是 Hall 实测方向
 *   fault : MC_Fault_e 位图：0x01 过温 / 0x02 过流 / 0x04 过压 / 0x08 欠压 /
 *           0x10 过载 / 0x20 Hall 非法 / 0x40 Hall 丢失
 *   hall  : Hall 原始组合 1~6 合法，0/7 非法
 *   en    : SPWM 驱动闸门，1=使能，0=硬关断
 *   duty  : target/current（先目标后实际），单位 PWM tick（满量程 3500；
 *           SPWM 内部幅值上限 2940≈84%，target 超过时实际调制按 2940）
 *   age   : 距上次合法 Hall 沿的毫秒数；用来观察堵转/信号丢失
 *   angle : Hall 观测的转子电角度 θr（单位度）
 *   mod   : 实际调制电角度 θmod = θr ± 超前角（单位度）
 *   vbus  : 母线电压 mV，过/欠压保护的判定值
 *
 * 只读 Motor_GetHandle() 快照 + 一路 Vbus。电流、Hall 参考/实测方向、
 * dt/step 等台架量不在这里打印，需要时看 Trace_Report()。
 *
 * 仅允许主循环上下文调用，严禁 ISR 内调用（GetHandle 非原子快照）。
 */
static void /*__attribute__((unused))*/ MAIN_SECTION Motor_Status_Report(void)
{
	static uint16_t s_cnt = 0;
	if (++s_cnt < 10) {
		return;
	}
	s_cnt = 0;
	printf("\n============================================\n");
	Motor_Handle_t *m = Motor_GetHandle();

	/* 电机状态经统一句柄读取：dir 为期望方向（不是 Hall 实测方向）。 */
	printf("StateMachine=%d dir=%s fault=0x%X Drive_EN=%d duty=%u[%u] age=%lums\n",
	       m->state, m->dir ? "REV" : "FWD",
	       (uint16_t)m->fault,
	       (uint16_t)m->drive_en, m->target_duty, m->current_duty,
	       (unsigned long)m->last_edge_age_ms);
	/* 转子电角度：θr = Hall 观测角，θmod = 实际调制角（打印单位：度） */
	{
		uint16_t rotor = m->rotor_angle16;
		uint16_t mod   = m->mod_angle16;
		uint16_t rotor_deg = (uint16_t)((((uint32_t)rotor * 360u) + 32768u) >> 16);
		uint16_t mod_deg   = (uint16_t)((((uint32_t)mod * 360u) + 32768u) >> 16);

		printf("angle=%uDeg mod=%uDeg vbus=%u mV\n",
		       (unsigned)rotor_deg, (unsigned)mod_deg,
		       (unsigned)MC_GetVbusMv());
	}

	printf("============================================\n");
}

/* ---------------- 台架诊断跟踪 Trace_Report ----------------
 * MOTOR_TRACE_EN=1：每 100ms 打一行；所有字段定宽，列位置固定，
 * 纵向扫描时 Ia/Ib/Ic/ibus 不会左右跳，便于直接对比电流变化。
 * 字段：t(ms) d=target/current(ticks) speed(rpm) Ia/Ib/Ic/ibus(mA)。
 * printf 走 17B 发送环形缓冲，整行约阻塞 6~10ms；产品构建务必置 0。
 * rpm 换算：p=2、T3CLK=273437.5Hz、相邻 Hall 沿 = 60° 电角度
 *   rpm = 60 / (6 × dt×3.657µs) / 2 = 1367187 / dt_ticks
 */
#define MOTOR_TRACE_EN        1
#define MOTOR_TRACE_PERIOD_MS 100u

static void MAIN_SECTION Trace_Report(void)
{
#if MOTOR_TRACE_EN
    static uint16_t s_ms = 0;
    Motor_Handle_t *m;
    uint16_t dt;
    uint16_t rpm = 0;

    if (++s_ms < MOTOR_TRACE_PERIOD_MS) {
        return;
    }
    s_ms = 0;

    m  = Motor_GetHandle();
    dt = m->hall_dt_ticks;
    if (dt != 0u) {
        rpm = (uint16_t)__builtin_divud(1367187UL, dt);   /* p=2 / 20kHz / T3:256 */
    }

    /* 所有数值字段定宽；ibus 为母线电流。 */
    printf("%5ums:[d:%4u/%4u] [speed=%4urpm] [Ia:%6dmA] [Ib:%6dmA] [Ic:%6dmA] [ibus:%5dmA]\n",
           (unsigned)MC_GetTickMs(),
           (unsigned)m->target_duty, (unsigned)m->current_duty, (unsigned)rpm,
           (int)MC_GetCurrentIamA(), (int)MC_GetCurrentIbmA(),
           (int)MC_GetCurrentIcmA(), (int)MC_GetCurrentIbusmA());
#endif
}

/* 状态机枚举 → 打印名（供 Fault_Snapshot_PrintOnce 等诊断输出复用） */
static const char* Motor_StateName(uint8_t state)
{
    switch (state) {
        case MOTOR_STATE_STOPPED:   return "STOPPED";
        case MOTOR_STATE_FAULT:     return "FAULT";
        case MOTOR_STATE_BOOTSTRAP: return "BOOTSTRAP";
        case MOTOR_STATE_CHARGING:  return "CHARGING";
        case MOTOR_STATE_READY:     return "READY";
        case MOTOR_STATE_STARTUP:   return "STARTUP";
        case MOTOR_STATE_RUNNING:   return "RUNNING";
        default:                    return "?";
    }
}

/* HALL_Dir_e → 打印名；0=FORWARD，1=REVERSE */
static const char* HallDirName(uint8_t dir)
{
    return (dir == (uint8_t)HALL_DIR_REV) ? "REVERSE" : "FORWARD";
}

/*
 * Fault_Snapshot_PrintOnce
 * 过流现场打印：故障锁存后由主循环 Tier-3 打印一次（ISR 只留现场）。
 *
 * [OC-SNAP] 跳闸瞬间的采样值：
 *   t=.....ms          跳闸时刻（MC_GetTickMs）
 *   mask=0x..          越限通道原始位图：bit0=Ia bit1=Ib bit2=Ic bit3=Ibus
 *   over=..            位图解码后的通道名（Ia/Ib/Ic/Ibus，可能多个）
 *   Ia/Ib/Ic           三相电流，单位 mA（只打印 mA，raw 不再打印）
 *   Ibus               母线电流，单位 mA
 *
 * [OC-CTX] 产生这组电流的最后一拍控制现场（Motor_PublishCtx 发布）：
 *   motor_state            状态机状态名：STOPPED/FAULT/BOOTSTRAP/CHARGING/READY/STARTUP/RUNNING
 *   hall_state             Hall 原始组合 1~6（0/7 非法）
 *   desired_direction      期望方向 s_direction：FORWARD/REVERSE
 *   reference_direction    观测器参考方向 HALL_GetDirection()
 *   measured_direction     Hall 实测方向 HALL_GetMeasuredDirection()
 *   duty=a/b               目标/实际占空幅值（PWM tick，满量程 3500）
 *   rotor_angle=..deg      转子电角度 θr（brad16 换算，保留 1 位小数）
 *   modulation_angle=..deg 实际调制电角度 θmod = θr ± 超前角
 *   hall_edge_age=..ms     距上次合法 Hall 沿的时间
 *   hall_interval=..tick(..ms,60deg) 60° Hall 间隔（T3CLK tick，1 tick≈3.657µs）
 *   speed=..rpm            由 hall_interval 换算的转速（p=2/20kHz：1367187/dt）
 *   angle_step=..deg/PWM   每 PWM 周期的角度增量（由 16.16 brad16 换算）
 */
static void MAIN_SECTION Fault_Snapshot_PrintOnce(void)
{
    MC_Fault_Snapshot_t s;
    uint16_t th10, mod10, rpm = 0;
    uint32_t interval_10us;
    int32_t  q, step_d10, step_whole, step_frac;

    if (!MC_Fault_SnapshotTake(&s)) {
        return;
    }

    if (s.ctx.dt_ticks != 0u) {
        rpm = (uint16_t)__builtin_divud(1367187UL, s.ctx.dt_ticks);
    }

    /* dt(tick) -> 0.01ms 单位：1 tick = 3.657us = 0.003657ms */
    interval_10us = ((uint32_t)s.ctx.dt_ticks * 3657u + 5000u) / 10000u;

    th10  = (uint16_t)((((uint32_t)s.ctx.rotor_angle16 * 3600u) + 32768u) >> 16);
    mod10 = (uint16_t)((((uint32_t)s.ctx.mod_angle16   * 3600u) + 32768u) >> 16);

    /* step Q16.16 brad16/PWM -> 0.1deg/PWM；先降 8 位再乘，避免 32 位溢出 */
    q = s.ctx.step_q16 / 256;
    step_d10   = (q * 3600 + ((q >= 0) ? 8388608 : -8388608)) / 16777216;
    step_whole = step_d10 / 10;
    step_frac  = step_d10 % 10;
    if (step_frac < 0) {
        step_frac = -step_frac;
    }

    /* mask 原始位图 + over 解码通道；电流只打印 mA，不加等宽空格（纸打印一次） */
    printf("\n[OC-SNAP] t=%ums mask=0x%X over=%s%s%s%s "
           "Ia=%dmA Ib=%dmA Ic=%dmA Ibus=%dmA\n",
           (unsigned)s.tick_ms, (unsigned)s.over_mask,
           (s.over_mask & 0x01u) ? "Ia" : "",
           (s.over_mask & 0x02u) ? " Ib" : "",
           (s.over_mask & 0x04u) ? " Ic" : "",
           (s.over_mask & 0x08u) ? " Ibus" : "",
           (int)s.ma_ia, (int)s.ma_ib, (int)s.ma_ic, (int)s.ma_ibus);

    printf("[OC-CTX ] motor_state=%s hall_state=%u\n",
           Motor_StateName(s.ctx.state), (unsigned)s.ctx.hall);

    printf("[OC-CTX ] desired_direction=%s reference_direction=%s "
           "measured_direction=%s\n",
           HallDirName(s.ctx.dir),
           HallDirName(s.ctx.active_dir),
           HallDirName(s.ctx.meas_dir));

    printf("[OC-CTX ] duty=%u/%u(target/actual) rotor_angle=%u.%udeg "
           "modulation_angle=%u.%udeg\n",
           (unsigned)s.ctx.target_duty, (unsigned)s.ctx.current_duty,
           (unsigned)(th10 / 10u), (unsigned)(th10 % 10u),
           (unsigned)(mod10 / 10u), (unsigned)(mod10 % 10u));

    printf("[OC-CTX ] hall_edge_age=%ums hall_interval=%utick(%u.%02ums,60deg) "
           "speed=%urpm angle_step=%ld.%01lddeg/PWM\n\n",
           (unsigned)s.ctx.edge_age_ms,
           (unsigned)s.ctx.dt_ticks,
           (unsigned)(interval_10us / 100u), (unsigned)(interval_10us % 100u),
           (unsigned)rpm,
           (long)step_whole, (long)step_frac);
}

int MAIN_SECTION main(void) {
    // initialize the device
    SYSTEM_Initialize();

    /*0_自检报告(紧随 MCC 初始化,立即调用)
     * SYSTEM_Initialize 末尾已开全局中断(system.c: INTERRUPT_GlobalEnable),
     * printf 可用;
	 */
    SelfCheck_Report();

    INTERRUPT_GlobalDisable();
    /*1_1_BSP初始化*/
    //中断关闭期间，禁用printf，否则会陷入串口阻塞
    GPIO_Configure_LEDS();
    GPIO_Configure_KEYS();
    BSP_Timer_Init();
    BSP_ICx_HW_Init(); /* IC 硬件: GPIO/PPS/ICxCON/IEC */
    BSP_ADC_Int_Register();

	/*1_2_器件初始化*/
    /* MCP4922 DAC 初始化 + 正余弦波形验证测试（查表在 ADC 中断 50us 时基内执行，
     * C 版查表→DAC1(CS=RA9)，汇编版查表→DAC2(CS=RD8)，通道A=sin 通道B=cos） */
    MCP4922_Init();

	/*1_3_测试模块*/
    TEST_Init();

    /*2_app init*/
    UartLframe_Init();
    MCProtocol_Init();   /* UART 帧协议回调由 mc_protocol 模块注册。负责上传故障 */
    MCButton_Init();     /* 按键消抖初始化 */
    Motor_Init();   /* 统一编排 motor 层 init：状态机/Ramp/SPWM/HALL/MC_Fault */
    MCFaultIndicator_Init();  /* LED 指示初始化(须在 GPIO_Configure_LEDS 之后) */

    /*3_中断使能*/
    INTERRUPT_GlobalEnable();

    //上电初始化，延时500ms。等待模拟信号稳定
    //接下来做电压保护，就不会出现误报故障的情况
    Delay_ms(500);
    while (1) {
        /* ===== Tier-4 事件驱动(无固定节拍,每轮跑) =====
         * UART 帧解析,收到上位机信息触发回调处理[无任务时迅速空转回到 Tier-2 检查] */
        UartLframe_Process();
        MCProtocol_PollFault();   /* 故障边沿,设备主动推送到上位机(须在 UartLframe_Process 之后) */

        /* ===== Tier-2 控制层(1ms,与 PWM/ADC 同步) =====
         * 状态机 + 缓变 + 故障裁决。ADC ISR 置 flag,主循环消费。
         * 节拍稳定不随 UART 抖动,自举 50ms 计时精度有保障。 */
        if (BSP_ADC_TimeBase_Is1msFlag()) {
            BSP_ADC_TimeBase_Clear1msFlag();
            MCButton_Tick1ms();
            Motor_Tick();
            MCFaultIndicator_Tick1ms();   /* LED 心跳/故障闪烁 */
            Trace_Report();               /* 台架诊断跟踪（MOTOR_TRACE_EN） */
        }

        /* ===== Tier-3 监控层(500ms 慢节拍) =====
         * 主循环存活心跳(LED0):卡死时冻住=告警 */
        if (BSP_ADC_TimeBase_Is500msFlag()) {
            BSP_ADC_TimeBase_Clear500msFlag();
            LED_Toggle(LED0);

            /* 过流现场：跳闸后打印一次（ISR 只留现场，printf 在主循环） */
            Fault_Snapshot_PrintOnce();

            Motor_Status_Report();
        }
    }

    return 1;
}
/**
 End of File
 */