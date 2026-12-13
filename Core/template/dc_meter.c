#include "dc_meter.h"

void DC_Meter_Init(DC_Meter_t* analyzer, uint32_t window_size) {
    analyzer->param.window_size = window_size;

    DC_Meter_Reset(analyzer);
}

void DC_Meter_Reset(DC_Meter_t* analyzer) {
    analyzer->_state.average   = 0.0f;
    analyzer->_state.min_value = 0.0f;
    analyzer->_state.max_value = 0.0f;
    analyzer->_state.count     = 0;

    analyzer->out.average        = 0.0f;
    analyzer->out.ripple         = 0.0f;
    analyzer->out.min_value      = 0.0f;
    analyzer->out.max_value      = 0.0f;
    analyzer->trigger.data_ready = false;
}

Float_t DC_Meter_Update(DC_Meter_t* analyzer, Float_t sample) {
    if (analyzer->_state.count == 0) {
        analyzer->_state.min_value = sample;
        analyzer->_state.max_value = sample;
    }
    else {
        if (sample < analyzer->_state.min_value) analyzer->_state.min_value = sample;
        if (sample > analyzer->_state.max_value) analyzer->_state.max_value = sample;
    }

    /* 递推平均：average += (sample - average) / count，避免累加大数 */
    analyzer->_state.count++;
    analyzer->_state.average +=
        (sample - analyzer->_state.average) / (Float_t)analyzer->_state.count;

    if (analyzer->param.window_size == 0u) {
        /* 无限窗口：每个点都更新，不清零 */
        analyzer->out.average    = analyzer->_state.average;
        analyzer->out.min_value  = analyzer->_state.min_value;
        analyzer->out.max_value  = analyzer->_state.max_value;
        analyzer->out.ripple     = analyzer->out.max_value - analyzer->out.min_value;
        analyzer->trigger.data_ready = true;
        return analyzer->out.average;
    }

    if (analyzer->_state.count >= analyzer->param.window_size) {
        analyzer->out.average    = analyzer->_state.average;
        analyzer->out.min_value  = analyzer->_state.min_value;
        analyzer->out.max_value  = analyzer->_state.max_value;
        analyzer->out.ripple     = analyzer->out.max_value - analyzer->out.min_value;
        analyzer->trigger.data_ready = true;

        analyzer->_state.average   = 0.0f;
        analyzer->_state.min_value = 0.0f;
        analyzer->_state.max_value = 0.0f;
        analyzer->_state.count     = 0;
    }

    return analyzer->out.average;
}

bool DC_Meter_Data_Ready(DC_Meter_t* analyzer) {
    if (analyzer->trigger.data_ready) {
        analyzer->trigger.data_ready = false;
        return true;
    }

    return false;
}
