#ifndef __SLAVE_CONTROL_H__
#define __SLAVE_CONTROL_H__

#include "mbase.h"
#include "sin_analyzer.h"
#include "qpr.h"
#include "soft_start.h"

/**
 * @brief 无通信并联的从逆变器控制（CCM，电流源）
 *
 * 采样：
 *   io2    = 从逆变器支路输出电流（滤波电容之后、公共负载/并联节点之前）
 *   itrunk = 干路电流（两台逆变器输出汇合后的总负载电流）
 *   两路必须同号：都以“从逆变器流向负载”为正；接反会变成正反馈。
 *
 * 控制：
 *   I2_rms* = Itrunk_rms / (1 + K)，K = Io1:Io2
 *   theta   = SOGI-PLL 从 itrunk 提取的基波相位
 *   i_o2*   = sqrt(2) * I2_rms* * sin(theta)
 *   QPR 直接控 io2；另加额定母线电压前馈（从机没有 u_o 采样）
 *
 * 与主机的配合：
 *   主机是 VCM，自动补足 Itrunk - I2；稳态自然满足 Io1/Io2 = K。
 *   从机不需要 CAN、同步线，也不需要知道主机电流。
 *
 * 重要：
 *   1. 从机待机时不要只把桥臂停在 50%。两台 LC 滤波器并在同一条交流
 *      母线上，会形成一个没有阻尼的环流谐振。待机就让 QPR 以 i_o2*=0
 *      运行，主动把本支路电流钉在 0（有源阻尼）。
 *   2. 前馈用的是额定 24 V RMS / 50 Hz 的电压，只对阻性/近似阻性负载
 *      成立。负载电流相位明显偏离电压时，关掉 SLAVE_USE_NOMINAL_FF，
 *      并给从机增加 u_o 采样做实测前馈。
 *   3. 从机不采 u_o，不能做预同步/幅值匹配。若输出没有继电器/预充，
 *      上电顺序必须是“主机先起压，从机电流环先在 0 电流待机，再缓升”。
 */

#define SLAVE_K_DEFAULT          1.0f   // K = Io1:Io2，题目定义
#define SLAVE_U_RMS_NOMINAL      24.0f
#define SLAVE_U_PEAK_NOMINAL     (SLAVE_U_RMS_NOMINAL * 1.41421356f)
#define SLAVE_UDC_NOMINAL        48.0f
#define SLAVE_I2_RMS_MAX         3.2f   // 从机份额上限；4 A 总电流、K=0.5 时约 2.67 A
#define SLAVE_MOD_MIN            (-0.96f)
#define SLAVE_MOD_MAX            0.96f
#ifndef SLAVE_USE_NOMINAL_FF
#define SLAVE_USE_NOMINAL_FF     1      // 阻性负载用 1；否则改 0 并加 u_o 采样
#endif

typedef enum {
    SLAVE_STATE_INIT = 0,
    SLAVE_STATE_STANDBY,
    SLAVE_STATE_WAIT_TRUNK,
    SLAVE_STATE_SOFT_START,
    SLAVE_STATE_RUN
} SlaveState_t;

typedef struct {
    struct {
        Float_t k_ratio;      // K = Io1:Io2
        Float_t sample_freq;  // 控制 ISR 频率，20 kHz
        Float_t i2_rms_max;
    } param;

    Sin_Analyzer_t trunk_analyzer;  // itrunk 的 RMS / theta
    QPR_t iout_qpr;                 // 电流内环
    Soft_Start_t soft_start;        // 份额 0→1 的斜坡

    volatile SlaveState_t state;
    volatile Float_t duty;

    Float_t i2_rms_ref;
    Float_t i2_amp_ref;
    Float_t trunk_rms;
    Float_t trunk_theta;
} Slave_Control_t;

/** 初始化从机控制器；调用一次。初始化后自动进入 WAIT_TRUNK（无按键启动）。 */
void Slave_Control_Init(Slave_Control_t* slave, Float_t k_ratio, Float_t sample_freq);

/** 运行中修改 K=Io1:Io2；下一拍生效，不需要复位。 */
void Slave_Control_SetK(Slave_Control_t* slave, Float_t k_ratio);

/** 复位环路、软启动；回到 STANDBY，输出 50%。 */
void Slave_Control_Reset(Slave_Control_t* slave);

/** 调试用启动：STANDBY → WAIT_TRUNK；正常上电不需要调用。 */
void Slave_Control_Start(Slave_Control_t* slave);

/** 调试用停止：任意态 → STANDBY；正常上电不需要调用。 */
void Slave_Control_Stop(Slave_Control_t* slave);

/**
 * @brief 20 kHz 控制步。
 * @param io2    从机支路输出电流采样值（A）
 * @param itrunk 干路电流采样值（A）
 * @return 占空比 0.0~1.0；0.5 为零输出
 * @note 必须在 ADC 规则组完成回调里，以固定 20 kHz 调用。
 */
Float_t Slave_Control_Update(Slave_Control_t* slave, Float_t io2, Float_t itrunk);

#endif // __SLAVE_CONTROL_H__
