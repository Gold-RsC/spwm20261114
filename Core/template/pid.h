#ifndef __PID_H__
#define __PID_H__

#include "mbase.h"
#include <math.h>

typedef struct {
    struct {
        Float_t kp;
        Float_t ki;

        Float_t out_min;
        Float_t out_max;
    } param;

    struct {
        Float_t previous_error;
    } _state;

    Float_t out;
} PI_t;

/**
 * @brief 初始化 PI 控制器
 *
 * @param controller PI 控制器 结构体指针
 * @param kp Proportional Gain
 * @param ki Integral Gain
 * @param out_min 输出最小值
 * @param out_max 输出最大值
 * @param init_value 初始输出值
 */
void PI_Init(PI_t* controller, Float_t kp, Float_t ki, Float_t out_min, Float_t out_max, Float_t init_value);

/**
 * @brief 更新 PI 控制器
 *
 * @param controller PI 控制器 结构体指针
 * @param now 实际值
 * @param target 目标值
 * @return Float_t PI 输出值
 */
Float_t PI_Update(PI_t* controller, Float_t now, Float_t target);

/**
 * @brief 复位 PI 控制器
 *
 * @param controller PI 控制器 结构体指针
 * @param init_value 初始输出值
 *
 * @note 清零误差历史与输出。用于启动、模式切换、故障恢复，
 *       避免上一阶段遗留的 previous_error 造成首拍冲击。
 */
void PI_Reset(PI_t* controller, Float_t init_value);

/**
 * @brief 直接设定 PI 输出
 *
 * @param controller PI 控制器 结构体指针
 * @param output 目标输出值
 *
 * @note 供双环无扰切换使用：让闲置环的输出持续跟踪当前生效的输出，
 *       切换瞬间不产生跳变。写入值同样受 out_min / out_max 限幅。
 */
void PI_Set_Output(PI_t* controller, Float_t output);


/**
 * @brief 纯比例控制器
 *
 * @details 位置式：out = clamp(kp * (target - now), out_min, out_max)。
 *          无内部状态，每次 Update 直接重算输出。
 */
typedef struct {
    struct {
        Float_t kp;
        Float_t out_min;
        Float_t out_max;
    } param;

    Float_t out;
} P_t;

/**
 * @brief 初始化 P 控制器
 *
 * @param controller P 控制器结构体指针
 * @param kp 比例增益
 * @param out_min 输出下限
 * @param out_max 输出上限
 * @param init_value 初始输出
 */
void P_Init(P_t* controller, Float_t kp, Float_t out_min, Float_t out_max, Float_t init_value);

/**
 * @brief 更新 P 控制器
 *
 * @param controller P 控制器结构体指针
 * @param now 实际值
 * @param target 目标值
 * @return Float_t P 输出
 */
Float_t P_Update(P_t* controller, Float_t now, Float_t target);

/**
 * @brief 复位 P 控制器
 *
 * @param controller P 控制器结构体指针
 * @param init_value 初始输出
 */
void P_Reset(P_t* controller, Float_t init_value);

/**
 * @brief 增量式 PD 控制器
 *
 * @details delta_u = kp * (e - e_prev) + kd * (e - 2*e_prev + e_prev2)
 *          D 项是误差的二阶差分，不除以 dt；kd 已吸收采样周期，
 *          数值需要按实际采样率重新整定。前两拍 D 为 0。
 */
typedef struct {
    struct {
        Float_t kp;
        Float_t kd;
        Float_t out_min;
        Float_t out_max;
    } param;

    struct {
        Float_t previous_error;
        Float_t previous_previous_error;
        uint8_t count;
    } _state;

    Float_t out;
} PD_t;

/**
 * @brief 初始化 PD 控制器
 *
 * @param controller PD 控制器结构体指针
 * @param kp 比例增益
 * @param kd 二阶差分增益（已含采样周期，需按采样率整定）
 * @param out_min 输出下限
 * @param out_max 输出上限
 * @param init_value 初始输出
 */
void PD_Init(PD_t* controller,
             Float_t kp,
             Float_t kd,
             Float_t out_min,
             Float_t out_max,
             Float_t init_value);

/**
 * @brief 更新 PD 控制器
 *
 * @param controller PD 控制器结构体指针
 * @param now 实际值
 * @param target 目标值
 * @return Float_t PD 输出
 */
Float_t PD_Update(PD_t* controller, Float_t now, Float_t target);

/**
 * @brief 复位 PD 控制器
 *
 * @param controller PD 控制器结构体指针
 * @param init_value 初始输出
 */
void PD_Reset(PD_t* controller, Float_t init_value);

/**
 * @brief 直接设定 PD 输出
 *
 * @param controller PD 控制器结构体指针
 * @param output 目标输出值
 *
 * @note 写入值受 out_min / out_max 限幅，供多环无扰切换使用。
 */
void PD_Set_Output(PD_t* controller, Float_t output);

/**
 * @brief 增量式 PID 控制器
 *
 * @details delta_u = kp * (e - e_prev) + ki * e + kd * (e - 2*e_prev + e_prev2)
 *          D 项对误差 e 做二阶差分，不除以 dt；kd 已吸收采样周期，需重新整定。
 *          前两拍 D 为 0。
 */
typedef struct {
    struct {
        Float_t kp;
        Float_t ki;
        Float_t kd;
        Float_t out_min;
        Float_t out_max;
    } param;

    struct {
        Float_t previous_error;
        Float_t previous_previous_error;
        uint8_t count;
    } _state;

    Float_t out;
} PID_t;

/**
 * @brief 初始化 PID 控制器
 *
 * @param controller PID 控制器结构体指针
 * @param kp 比例增益
 * @param ki 积分增益（每次 Update 累加，不乘 dt）
 * @param kd 二阶差分增益（已含采样周期，需按采样率整定）
 * @param out_min 输出下限
 * @param out_max 输出上限
 * @param init_value 初始输出
 */
void PID_Init(PID_t* controller,
              Float_t kp,
              Float_t ki,
              Float_t kd,
              Float_t out_min,
              Float_t out_max,
              Float_t init_value);

/**
 * @brief 更新 PID 控制器
 *
 * @param controller PID 控制器结构体指针
 * @param now 实际值
 * @param target 目标值
 * @return Float_t PID 输出
 */
Float_t PID_Update(PID_t* controller, Float_t now, Float_t target);

/**
 * @brief 复位 PID 控制器
 *
 * @param controller PID 控制器结构体指针
 * @param init_value 初始输出
 */
void PID_Reset(PID_t* controller, Float_t init_value);

/**
 * @brief 直接设定 PID 输出
 *
 * @param controller PID 控制器结构体指针
 * @param output 目标输出值
 *
 * @note 写入值受 out_min / out_max 限幅，供多环无扰切换使用。
 */
void PID_Set_Output(PID_t* controller, Float_t output);

#endif
