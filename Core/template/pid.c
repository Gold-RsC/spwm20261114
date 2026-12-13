#include "pid.h"

void PI_Init(PI_t* controller, Float_t kp, Float_t ki, Float_t out_min, Float_t out_max, Float_t init_value) {
    memset(controller, 0, sizeof(*controller));

    controller->param.kp      = kp;
    controller->param.ki      = ki;
    controller->param.out_min = out_min;
    controller->param.out_max = out_max;

    /* 初始化历史误差与输出，避免第一次 PI_Update 的微分项受未初始化数据影响 */
    PI_Reset(controller, init_value);
}

Float_t PI_Update(PI_t* controller, Float_t now, Float_t target) {

    Float_t error     = target - now;
    Float_t delta_out = controller->param.kp * (error - controller->_state.previous_error)  // p
                        + controller->param.ki * error;                                     // i

    controller->_state.previous_error = error;
    controller->out += delta_out;
    controller->out = clamp(controller->out, controller->param.out_min, controller->param.out_max);
    return controller->out;
}

void PI_Reset(PI_t* controller, Float_t init_value) {
    controller->_state.previous_error = 0.0f;
    controller->out                   = init_value;
}

void PI_Set_Output(PI_t* controller, Float_t output) {
    controller->out = clamp(output, controller->param.out_min, controller->param.out_max);
}

void P_Init(P_t* controller, Float_t kp, Float_t out_min, Float_t out_max, Float_t init_value) {
    memset(controller, 0, sizeof(*controller));

    controller->param.kp      = kp;
    controller->param.out_min = out_min;
    controller->param.out_max = out_max;

    P_Reset(controller, init_value);
}

Float_t P_Update(P_t* controller, Float_t now, Float_t target) {
    Float_t error = target - now;

    controller->out = clamp(controller->param.kp * error, controller->param.out_min, controller->param.out_max);
    return controller->out;
}

void P_Reset(P_t* controller, Float_t init_value) {
    controller->out = init_value;
}

void PD_Init(PD_t* controller,
             Float_t kp,
             Float_t kd,
             Float_t out_min,
             Float_t out_max,
             Float_t init_value) {
    memset(controller, 0, sizeof(*controller));

    controller->param.kp      = kp;
    controller->param.kd      = kd;
    controller->param.out_min = out_min;
    controller->param.out_max = out_max;

    PD_Reset(controller, init_value);
}

Float_t PD_Update(PD_t* controller, Float_t now, Float_t target) {
    Float_t error = target - now;
    Float_t delta = controller->param.kp * (error - controller->_state.previous_error);

    /* D 项：误差的二阶差分，不除以 dt */
    if (controller->param.kd != 0.0f && controller->_state.count >= 2u) {
        Float_t second_difference =
            error - 2.0f * controller->_state.previous_error + controller->_state.previous_previous_error;
        delta += controller->param.kd * second_difference;
    }

    controller->out += delta;
    controller->out = clamp(controller->out, controller->param.out_min, controller->param.out_max);

    controller->_state.previous_previous_error = controller->_state.previous_error;
    controller->_state.previous_error          = error;
    if (controller->_state.count < 2u) {
        controller->_state.count++;
    }
    return controller->out;
}

void PD_Reset(PD_t* controller, Float_t init_value) {
    controller->_state.previous_error          = 0.0f;
    controller->_state.previous_previous_error = 0.0f;
    controller->_state.count                   = 0;
    controller->out                            = init_value;
}

void PD_Set_Output(PD_t* controller, Float_t output) {
    controller->out = clamp(output, controller->param.out_min, controller->param.out_max);
}

void PID_Init(PID_t* controller,
              Float_t kp,
              Float_t ki,
              Float_t kd,
              Float_t out_min,
              Float_t out_max,
              Float_t init_value) {
    memset(controller, 0, sizeof(*controller));

    controller->param.kp              = kp;
    controller->param.ki              = ki;
    controller->param.kd      = kd;
    controller->param.out_min = out_min;
    controller->param.out_max         = out_max;

    PID_Reset(controller, init_value);
}

Float_t PID_Update(PID_t* controller, Float_t now, Float_t target) {
    Float_t error = target - now;
    Float_t delta = controller->param.kp * (error - controller->_state.previous_error)  // p
                    + controller->param.ki * error;                                     // i

    /* D 项：误差的二阶差分，不除以 dt；前两拍历史未齐，D 为 0 */
    if (controller->param.kd != 0.0f && controller->_state.count >= 2u) {
        Float_t second_difference =
            error - 2.0f * controller->_state.previous_error + controller->_state.previous_previous_error;

        delta += controller->param.kd * second_difference;  // d
    }

    controller->out += delta;
    controller->out = clamp(controller->out, controller->param.out_min, controller->param.out_max);

    controller->_state.previous_previous_error = controller->_state.previous_error;
    controller->_state.previous_error          = error;
    if (controller->_state.count < 2u) {
        controller->_state.count++;
    }
    return controller->out;
}

void PID_Reset(PID_t* controller, Float_t init_value) {
    controller->_state.previous_error          = 0.0f;
    controller->_state.previous_previous_error = 0.0f;
    controller->_state.count                   = 0;
    controller->out                            = init_value;
}

void PID_Set_Output(PID_t* controller, Float_t output) {
    controller->out = clamp(output, controller->param.out_min, controller->param.out_max);
}
