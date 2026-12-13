#ifndef __DC_METER_H__
#define __DC_METER_H__

#include "mbase.h"

/**
 * @brief 直流量测量
 *
 * @details 按窗口统计直流量的平均值与纹波峰峰值：
 *              average = 窗口内均值
 *              ripple  = 窗口内最大值 - 最小值
 *
 *          window_size > 0 时为有限窗口，每累加满 window_size 个点更新一次；
 *          window_size == 0 时为无限窗口，每个采样点都更新（不周期清零）。
 *          平均值用递推平均计算，不累加大数，长时间运行不会溢出。
 *          纹波峰峰值是 DC-DC 类赛题的直接评分项。有限窗口应覆盖整数个
 *          开关周期，否则纹波会被截断而偏小。
 */
typedef struct {

    struct {
        uint32_t window_size;  // 窗口长度；0 表示无限窗口
    } param;

    struct {
        Float_t average;  // 递推平均：有限窗口内 / 无限窗口全部历史

        Float_t min_value;  // 当前窗口（无限模式为全部历史）的最小值
        Float_t max_value;  // 当前窗口（无限模式为全部历史）的最大值

        uint64_t count;  // 已累加点数；有限窗口每个窗口清零
    } _state;

    struct {
        bool data_ready;  // 有新结果，由 DC_Meter_Data_Ready() 检查并清除
    } trigger;

    struct {
        Float_t average;  // 平均值
        Float_t ripple;   // 纹波峰峰值 = max_value - min_value

        Float_t min_value;  // 最近一个窗口（无限模式为全部历史）的最小值
        Float_t max_value;  // 最近一个窗口（无限模式为全部历史）的最大值
    } out;

} DC_Meter_t;

/**
 * @brief 初始化直流量测量
 *
 * @param analyzer 直流量测量结构体指针
 * @param window_size 窗口长度；0 表示无限窗口
 *
 * @note window_size == 0 时每个采样点都更新输出，不再周期清零。
 */
void DC_Meter_Init(DC_Meter_t* analyzer, uint32_t window_size);

/**
 * @brief 复位直流量测量
 *
 * @param analyzer 直流量测量结构体指针
 *
 * @note 清空累加状态；无限模式下会清空全部历史。
 */
void DC_Meter_Reset(DC_Meter_t* analyzer);

/**
 * @brief 更新直流量测量状态
 *
 * @param analyzer 直流量测量结构体指针
 * @param sample 采样值
 * @return Float_t 最新一次的平均值
 *
 * @note 需以固定的采样周期逐点调用。有限窗口每满 window_size 个点更新一次；
 *       window_size == 0 时每个点都更新。有新结果时 trigger.data_ready 置位，
 *       用 DC_Meter_Data_Ready() 检查并清除。
 */
Float_t DC_Meter_Update(DC_Meter_t* analyzer, Float_t sample);

/**
 * @brief 检查并清除 data_ready
 *
 * @param analyzer 直流量测量结构体指针
 * @return true 有新结果（本次调用已清除标志）；false 没有新结果
 *
 * @note 推荐用它替代直接读写 trigger.data_ready。
 */
bool DC_Meter_Data_Ready(DC_Meter_t* analyzer);

#endif
