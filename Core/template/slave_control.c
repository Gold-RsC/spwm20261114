#include "slave_control.h"
#include "sin_lut.h"

/*
 * 从机控制实现。所有量都用 Float_t（float），与 STM32 模板一致。
 *
 * 关键顺序（每个 20 kHz tick）：
 *   1. 用 itrunk 更新 Sin_Analyzer（SOGI + 周期 RMS + theta）
 *   2. 干路未锁定时 QPR 0 A 有源阻尼
 *   3. 锁定后直接调用 Soft_Start，alpha 0→1
 *   4. QPR 更新 -> 调制 -> 占空比
 *
 * 注意 QPR_Update 的参数顺序是 (now, target)，不是 (target, now)。
 */

#define SLAVE_INV_SQRT2 0.70710678f
#define SLAVE_START_TRUNK_RMS 0.5f
#define SLAVE_SOFT_START_SECONDS 0.5f

static Float_t clamp_mod(Float_t m) {
    return clamp(m, SLAVE_MOD_MIN, SLAVE_MOD_MAX);
}

static void slave_output_off(Slave_Control_t* slave) {
    slave->duty = 0.5f;
}

void Slave_Control_Init(Slave_Control_t* slave, Float_t k_ratio, Float_t sample_freq) {
    if (slave == NULL) {
        return;
    }
    memset(slave, 0, sizeof(*slave));
    slave->param.k_ratio     = (k_ratio > 0.0f) ? k_ratio : SLAVE_K_DEFAULT;
    slave->param.sample_freq = (sample_freq > 0.0f) ? sample_freq : 20000.0f;
    slave->param.i2_rms_max  = SLAVE_I2_RMS_MAX;

    /* itrunk 门限低一些，主机刚起压时就能锁相 */
    Sin_Analyzer_Init(&slave->trunk_analyzer, slave->param.sample_freq, 40.0f, 60.0f, 0.05f);

    /* QPR：Kp=0.1，Kr=10，带宽 5 Hz；与仿真/模板一致 */
    QPR_Init(&slave->iout_qpr, 0.1f, 10.0f, GRID_FREQUENCY, 5.0f, slave->param.sample_freq,
             SLAVE_MOD_MIN, SLAVE_MOD_MAX, 0.0f);

    /* 份额 0→1 用 0.5 s 斜坡：step 按每次 20 kHz 调用计 */
    Soft_Start_Init(&slave->soft_start, 1.0f / (SLAVE_SOFT_START_SECONDS * slave->param.sample_freq),
                    0.0f);

    /* 无按键：初始化后直接进入 WAIT_TRUNK，QPR 以 0 A 闭环等待干路建立；
     * i_trunk 锁定且 RMS>0.5 A 后自动软启动，不需要外部 Start 调用。
     * 需要手动停止时仍可调用 Slave_Control_Stop。 */
    slave->state = SLAVE_STATE_WAIT_TRUNK;
    slave_output_off(slave);
}

void Slave_Control_SetK(Slave_Control_t* slave, Float_t k_ratio) {
    if (slave != NULL && k_ratio > 0.0f) {
        slave->param.k_ratio = k_ratio;
    }
}

void Slave_Control_Reset(Slave_Control_t* slave) {
    if (slave == NULL) {
        return;
    }
    Sin_Analyzer_Reset(&slave->trunk_analyzer);
    QPR_Reset(&slave->iout_qpr, 0.0f);
    Soft_Start_Reset(&slave->soft_start);

    slave->i2_rms_ref  = 0.0f;
    slave->i2_amp_ref  = 0.0f;
    slave->trunk_rms   = 0.0f;
    slave->trunk_theta = 0.0f;
    slave->state       = SLAVE_STATE_STANDBY;
    slave_output_off(slave);
}

void Slave_Control_Start(Slave_Control_t* slave) {
    if (slave == NULL) {
        return;
    }
    Slave_Control_Reset(slave);
    slave->state = SLAVE_STATE_WAIT_TRUNK;
}

void Slave_Control_Stop(Slave_Control_t* slave) {
    if (slave == NULL) {
        return;
    }
    Slave_Control_Reset(slave);
}

Float_t Slave_Control_Update(Slave_Control_t* slave, Float_t io2, Float_t itrunk) {
    if (slave == NULL) {
        return 0.5f;
    }

    /* 1. 分析器每拍更新；没有故障逻辑 */
    Sin_Analyzer_Update(&slave->trunk_analyzer, itrunk);
    slave->trunk_rms   = slave->trunk_analyzer.out.rms;
    slave->trunk_theta = slave->trunk_analyzer.out.theta;

    if (slave->state == SLAVE_STATE_INIT || slave->state == SLAVE_STATE_STANDBY) {
        slave_output_off(slave);
        return slave->duty;
    }

    /* 2. 干路未锁定/太小：这是唯一需要“等待”的条件。
     *    QPR 仍以 0 电流闭环，给从机 LC 做有源阻尼；Soft_Start 复位。 */
    if (!slave->trunk_analyzer.out.locked || slave->trunk_rms <= SLAVE_START_TRUNK_RMS) {
        Soft_Start_Reset(&slave->soft_start);
        slave->state      = SLAVE_STATE_WAIT_TRUNK;
        slave->i2_rms_ref = 0.0f;
        slave->i2_amp_ref = 0.0f;
        Float_t m_qpr = QPR_Update(&slave->iout_qpr, io2, 0.0f);
        slave->duty = 0.5f + 0.5f * clamp_mod(m_qpr);
        return slave->duty;
    }

    /* 3. 直接调用 Soft_Start：alpha 从 0 斜坡到 1。
     *    alpha<1 就是 SOFT_START，alpha=1 就是 RUN；不需要另外的切换状态。 */
    Float_t alpha = Soft_Start_Update(&slave->soft_start, 1.0f);
    slave->state = (alpha >= 0.999f) ? SLAVE_STATE_RUN : SLAVE_STATE_SOFT_START;

    /* K = Io1:Io2 → 从机份额 = 1/(1+K)。若代码用 k=Io2/Io1，改成 k/(1+k)。 */
    Float_t share = 1.0f / (1.0f + slave->param.k_ratio);
    Float_t target_rms = slave->trunk_rms * share * alpha;

    slave->i2_rms_ref = clamp(target_rms, 0.0f, slave->param.i2_rms_max);
    slave->i2_amp_ref = slave->i2_rms_ref / SLAVE_INV_SQRT2;

    Float_t sin_theta = Sin_Lut_Get(slave->trunk_theta);
    Float_t i_ref     = slave->i2_amp_ref * sin_theta;

    Float_t m_qpr = QPR_Update(&slave->iout_qpr, io2, i_ref);
    Float_t m_ff  = 0.0f;
#if SLAVE_USE_NOMINAL_FF
    /* 从机没有 u_o 采样，用“主机稳压到 24 V RMS”的额定值前馈。
     * 阻性负载下 theta_itrunk 与 u_o 同相；非阻性负载必须关掉或改实测。 */
    m_ff = SLAVE_U_PEAK_NOMINAL * sin_theta / SLAVE_UDC_NOMINAL;
#endif
    Float_t m = clamp_mod(m_qpr + m_ff);
    slave->duty = 0.5f + 0.5f * m;
    return slave->duty;
}
