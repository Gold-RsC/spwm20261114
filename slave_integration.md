# 从逆变器（CCM，无通信并联）集成说明

对应代码：`Core/template/slave_control.c` / `slave_control.h`。

主逆变器代码在 `Core/Src/main.c`；从逆变器建议**单独建一个 CubeMX 工程**（同一块 G474
也可以，但两台机器必须是两套独立 MCU/工程）。下面只讲从机工程要改什么。

---

## 1. 采样通道

从机只采两路电流：

| ADC1 规则组 | 信号 | 说明 |
|---|---|---|
| Rank 1 / IN1（PA0） | `i_o2` | 从机支路输出电流，滤波电容之后、公共节点之前 |
| Rank 2 / IN2（PA1） | `i_trunk` | 干路总负载电流，两台输出汇合之后 |

从机**不需要** `u_o` 采样（本方案），所以原来主机工程里的 UOUT 通道可以改成
`i_trunk`。ADC 配置沿用主机：

- 12.5 周期（源阻抗高就 47.5/92.5）；
- DMA 循环，半字；
- HRTIM TRG1（CMP4）触发；
- Vrefint 注入组慢采（640.5 周期，TRG2，postscaler 2000）；
- `ADC1_2_IRQn` 使能，`ADC1_2_IRQHandler` 调 `HAL_ADC_IRQHandler(&hadc1)`；
- `config_adc.h` 里 `ADC1_CHANNEL_NUM = 2`，不要动。

标定：

```c
/* 示例系数，必须按你的霍尔/采样电阻重新标定 */
io2    = adc_calibrated_mv[0] * K_IO2    + B_IO2;    /* A */
itrunk = adc_calibrated_mv[1] * K_ITRUNK + B_ITRUNK; /* A */
```

用 0 A、1 A、2 A 三点（或至少两点）拟合；`i_o2` 的增益误差直接进 K 比例误差，
`i_trunk` 的增益误差同时影响份额和相位。

---

## 2. 把模块加进工程

`Core/template` 已经在 include path 和 source path 里，`slave_control.c` 会被
CubeIDE 自动编译。确认：

- `slave_control.h` 被 `main.c` include；
- `mbase.h`、`qpr.h`、`sin_analyzer.h`、`soft_start.h`、`protect.h` 都能找到；
- 不需要改 `qpr.c` / `sin_analyzer.c`。

---

## 3. main.c 集成骨架

下面只给关键部分；HRTIM 初始化、`set_pwm()`、ADC 校准/启动、`SystemClock_Config()`
与主机工程相同。

```c
/* USER CODE BEGIN Includes */
#include "slave_control.h"
/* USER CODE END Includes */

/* USER CODE BEGIN PV */
Slave_Control_t slave;

#define SLAVE_K_RATIO   1.0f      /* K = Io1:Io2；题目范围 0.5~2 */
#define SLAVE_FREQ      20000.0f
#define FREQ            20000
#define REP             5000
#define HALF_REP        (REP / 2)
/* USER CODE END PV */

/* 和主机相同的 PWM 设置：d=0.5 为零输出 */
static void set_pwm(float duty)
{
    CHRTIM_Compare_Set(HRTIM_TIMERINDEX_MASTER, HRTIM_COMPAREUNIT_1,
                       HALF_REP * (1.0f - duty));
    CHRTIM_Compare_Set(HRTIM_TIMERINDEX_MASTER, HRTIM_COMPAREUNIT_2,
                       HALF_REP * (1.0f + duty));
}

/* ADC 规则组完成回调，20 kHz */
void ADC_IT_cbks(void)
{
    float io2    = adc_calibrated_mv[0] * 0.009803f - 12.2653f;  /* 改成你的标定 */
    float itrunk = adc_calibrated_mv[1] * 0.009803f - 12.2653f;  /* 改成你的标定 */

    float duty = Slave_Control_Update(&slave, io2, itrunk);
    set_pwm(duty);
}
```

初始化（在 `MX_*_Init()` 之后、`CADC_Start()` 之前）：

```c
Slave_Control_Init(&slave, SLAVE_K_RATIO, SLAVE_FREQ);
/* Init 内部已经进入 WAIT_TRUNK：QPR 以 0 A 闭环，duty 由 QPR 输出。
 * 不要在这里再调用 Slave_Control_Reset，否则会退回 STANDBY。 */

ADC_IT_Callbacks_t cbks = {
    .regular_conv_cplt_cbk = ADC_IT_cbks,
    .injected_conv_cplt_cbk = NULL,
};
ADC_IT_Callbacks_Register(&cbks);
CADC_Start();

CHRTIM_Timer_Start(HRTIM_TIMERID_MASTER | HRTIM_TIMERID_TIMER_A | HRTIM_TIMERID_TIMER_B);
CHRTIM_Output_Start(HRTIM_OUTPUT_TA1 | HRTIM_OUTPUT_TA2
                    | HRTIM_OUTPUT_TB1 | HRTIM_OUTPUT_TB2);
```

**无按键/无 LED**：`Slave_Control_Init` 已自动进入 `WAIT_TRUNK`；`i_trunk` 锁定且
RMS>0.5 A 后自动软启动，不需要 `flag_key1/flag_key2`，也不需要主循环轮询。
`Slave_Control_Start/Stop` 只保留作调试接口，正常上电不用调用；当前代码没有故障/保护状态。

主循环只做 VOFA：

```c
while (1) {
    Float_t a[] = { /* 见下 */ };
    Vofa_JustFloat(a, numof(a));
}
```

VOFA 建议通道：

```c
Float_t a[] = {
    io2, itrunk,
    slave.trunk_rms, slave.trunk_theta,
    slave.i2_rms_ref, slave.i2_amp_ref,
    slave.duty, (Float_t)slave.state
};
Vofa_JustFloat(a, numof(a));
```

---

## 4. 从机启动流程（Soft_Start 直接嵌套）

代码里没有独立的故障状态机；只有“干路是否锁定”一个条件 + `Soft_Start` 斜坡。
`SLAVE_STATE_*` 只是给 VOFA 看的标签，不参与复杂切换。

```
上电 Initialize
  │ Slave_Control_Init 自动置位
  ▼
WAIT_TRUNK ── QPR 以 i_o2*=0 闭环（有源阻尼），duty 由 QPR 输出
  │ i_trunk PLL locked 且 Itrunk_rms > 0.5 A
  ▼
SOFT_START ── α: 0→1（0.5 s），I2* = α·Itrunk/(1+K)
  │ α=1
  ▼
RUN ── I2* = Itrunk/(1+K)，QPR(i_o2) + 额定电压前馈
  │ 干路失锁/小于 0.5 A
  ▼
WAIT_TRUNK（QPR 0 A 闭环）
```

### 为什么 WAIT_TRUNK 要跑 QPR

两台逆变器的 LC 滤波器都并在公共交流母线上。从机如果只把桥臂停在 50%（差模
输出 0），它的电感仍然通过开关管接到母线，和电容形成一条无阻尼通路；两台滤波器
之间会有一个环流谐振模式。仿真里这个模式会自己长到 8 A，主机电流会冲高。

WAIT_TRUNK 让 QPR 以 `i_o2*=0` 闭环，等于用从机电流环给这条通路加有源阻尼；
电流环会主动把本支路输出电流钉在 0。**不要**把 WAIT_TRUNK 写成
`duty=0.5; return;`。

---

## 5. K 比例

```c
K = Io1:Io2;                    /* 题目定义 */
share = 1.0f / (1.0f + K);      /* 从机份额 */
I2_rms_ref = Itrunk_rms * share;
```

若你的代码习惯 `k = Io2/Io1`，改成：

```c
share = k / (1.0f + k);
```

不要把 `K` 和 `k` 混用；否则 K=2 会被算成 1/3 或 2/3，误差直接超 5%。

运行中改 K（例如串口指令）直接调：

```c
Slave_Control_SetK(&slave, 2.0f);   /* K=Io1:Io2；下一拍生效 */
```

---

## 6. 额定电压前馈的边界

`SLAVE_USE_NOMINAL_FF=1` 时：

```c
m_ff = 33.9f * sin(theta_trunk) / 48.0f;
```

它假设：

- 主机把公共母线稳到 24 V RMS；
- 负载是阻性/近似阻性，所以 `i_trunk` 与 `u_o` 同相。

如果负载电流相位明显偏离电压（大电感/大电容/整流负载），这个前馈相位就错了，
QPR 会被迫用更大的误差去修正。此时：

1. 先设 `SLAVE_USE_NOMINAL_FF=0`，确认 QPR 自己能稳住；
2. 或者给从机增加 `u_o` 采样，用 `m_ff = u_o/Udc` 替代额定值。

从机没有 `u_o` 采样时，也**不能**做并网预同步/幅值匹配；并网阶段必须另加电压
采样或继电器/预充。

---

## 7. 上电与调试顺序

1. 从机单独上电，ADC 两路零点/增益标定；示波器看四路 PWM、死区。
2. 主机单机 VCM 起压到 24 V；从机不接功率输出（或继电器断开）。
3. 从机 PWM 使能，QPR 0 A 闭环；用电流探头看 `i_o2` 是否在 0 附近，无自激。
4. 从机接公共母线（无继电器就按“先 0 A 闭环再缓升”）；确认 `i_trunk` 的
   `rms/freq/theta/locked`。
5. 从机初始化后自动进入 WAIT_TRUNK；`i_trunk` 锁定后份额自动 0→1 缓升；
   看 `i_o2` 跟踪、`i_trunk` 是否约为 `i_o2*(1+K)`。
6. K=1 稳定后，再试 K=2、K=0.5；再切负载 12 Ω→6 Ω。
7. 干路丢失：拔掉 `i_trunk` 信号，确认从机回 WAIT_TRUNK（QPR 0 A 闭环）；
   当前代码没有故障保护，过流/过压要靠电源限流和硬件保护。

---

## 8. 常见问题

| 现象 | 可能原因 | 处理 |
|---|---|---|
| 从机待机时两台电流自己增大 | 从机停在 50%，LC 环流谐振 | WAIT_TRUNK 用 QPR 0 A 闭环 |
| K 比例总是差 5% 以上 | `i_o2` 增益没标定；QPR 幅值静差；前馈相位错 | 两点标定；开额定前馈；检查负载是否阻性 |
| 从机一启动主机电流冲高 | 份额斜坡太快；QPR 参考跳变；从机相位不对 | 0.5 s 软启动；检查 `theta_trunk`；先 0.5 A；硬件限流 |
| 从机 PLL 不锁 | `i_trunk` 太小/偏置太大；采样有直流 | 等主机起压到 >0.5 A；检查霍尔零点；加高通/去偏 |
| 负载切换时电压跌很多 | 主机电压环只有 50 Hz 更新，暂态靠积分 | 先保稳态 0.2%；要更好暂态就加负载电流前馈/提高带宽 |
| 从机 QPR 输出饱和 | 份额上限/前馈太大；母线电压不是 48 V | 检查 `SLAVE_I2_RMS_MAX`、`SLAVE_UDC_NOMINAL`、实际母线 |
| 从机电流越给越大 | `i_trunk` 或 `i_o2` 符号接反；K 用了倒数 | 两路都按“流出逆变器为正”接线；确认 `share=1/(1+K)` |
