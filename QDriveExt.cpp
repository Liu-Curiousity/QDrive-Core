/**
 * @file        QD4310.cpp
 * @brief       QD4310电机控制库
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-11-25
 * @version     V1.4.1
 * @note
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2025-12-28, 将FOC非核心功能剥离,使用QD4310类集FOC实现解耦
 *		        V1.0.1创建于2026-1-9, 添加更多错误判断
 *		        V1.0.2创建于2026-3-8, 优化储存函数接口、优化qd4310设置api
 *		        V1.1.0创建于2026-3-9, 添加UART波特率设置功能
 *		        V1.2.0创建于2026-3-29, restore移至QD4310类内
 *		        V1.2.1创建于2026-5-5, 调整PID参数存储位置
 *		        V1.3.0创建于2026-5-30, 优化初始化时从储存器读取参数的流程,添加清除校准数据的功能
 *		        V1.3.1修改于2026-6-14,适配PID重构,修复若干问题
 *		        V1.4.0修改于2026-7-2,添加错误检测
 *		        V1.4.1修改于2026-11-25,电压错误添加消抖，防止误报
 * @copyright   (c) 2026 QDrive
 */

#include "QDriveExt.h"
#include "QDrive_cfg.h"
#include <algorithm>
#include <numbers>
#include <numeric>

using namespace std;

bool QDriveExt::stop() {
    QDRIVE_IRQ_MUTEX mutex;
    // TODO:disable无法调用子类stop()
    QDrive::stop();
    if (!is_started()) {
        pid_speed.reset();
        pid_angle.reset();
        ctrl(CtrlType::CurrentCtrl, 0);
        return true;
    }
    return false;
}

auto QDriveExt::anticogging_calibrate() -> CalibrationStatus {
    if (!is_enabled()) return CalibrationStatus::EnvironmentError;    // 如果没有使能,则不能校准
    if (!is_calibrated()) return CalibrationStatus::EnvironmentError; // 如果没有基础校准,则不能校准
    if (is_started()) return CalibrationStatus::Busy;                 // 如果已经启动,则不能校准
    if (!anticogging_map) return CalibrationStatus::EnvironmentError; // 如果补偿表指针为空,则不能校准
    anticogging_calibrated = false;                                   // 标记为未校准

    ctrl(CtrlType::CurrentCtrl, 0); // 释放电机
    anticogging_calibrating = true; // 开始校准,即开始闭环控制
    QDRIVE_DELAY_MS(5);
    // 读取电角度零点校准后的电机角度,并确定补偿表开始索引
    auto index = static_cast<uint16_t>(get_angle() * numbers::inv_pi_v<float> * 0.5f * map_len);
    ctrl(CtrlType::AngleCtrl, numbers::pi_v<float> * 2 * index / map_len); // 先定位到前一个点,并延时做准备
    QDRIVE_DELAY_MS(20);
    float angle_ = 0, iq_ = 0;
    // 采集初期几个点不可信任,多采集30个点将其覆盖
    for (int i = 0; i < map_len + 30; ++i) {
        index = (index + 1) % map_len;
        ctrl(CtrlType::AngleCtrl, numbers::pi_v<float> * 2 * index / map_len);
        float speed_ = 0.03f;
        while (abs(angle_ - numbers::pi_v<float> * 2 * index / map_len) > numbers::pi_v<float> * 2 / map_len / 10 ||
               abs(speed_) > 0.008f) {
            // 0度2pi度溢出补偿
            float tmp = get_angle();
            if (numbers::pi_v<float> * 2 * index / map_len > 6.2 && tmp < 0.1) tmp += numbers::pi_v<float> * 2;
            if (numbers::pi_v<float> * 2 * index / map_len < 0.1 && tmp > 6.2) tmp -= numbers::pi_v<float> * 2;
            // 过个低通
            angle_ = angle_ * 0.8f + tmp * 0.2f;
            speed_ = speed_ * 0.97f + get_speed() * 0.03f;
            iq_ = iq_ * 0.80f + get_current() * 0.20f;
            QDRIVE_DELAY_MS(1);
        }
        anticogging_map[index] = iq_;
    }
    ctrl(CtrlType::CurrentCtrl, 0);  // 释放电机
    anticogging_calibrating = false; // 结束校准,即关闭闭环控制
    // 后处理:将补偿表平移到0点(应为正转校准时的Iq平均值大于0(需推动转子转动))
    const float anticogging_avg = accumulate(anticogging_map, anticogging_map + map_len, 0.0f) / map_len;
    for (int i = 0; i < map_len; ++i) {
        anticogging_map[i] -= anticogging_avg;
    }
    anticogging_calibrated = true;
    return CalibrationStatus::Success;
}

void QDriveExt::ctrl(CtrlType ctrl_type, float value, float param1, float param2, float param3, float param4) {
    QDRIVE_IRQ_MUTEX mutex;
    const bool type_changed = ctrl_cmd.type != ctrl_type;
    update_feedback();

    switch (ctrl_type) {
        case CtrlType::CurrentCtrl:
            ctrl_cmd.current = value;
            break;
        case CtrlType::SpeedCtrl:
            ctrl_cmd.speed = value;
            ctrl_cmd.accel = param1;
            if (type_changed) {
                pid_speed.reset(); // 重置PID速度环
                planner.reset(feedback.speed);
            }
            break;
        case CtrlType::LowSpeedCtrl:
            ctrl_cmd.low_speed = value;
            if (!isnan(max_speed)) ctrl_cmd.low_speed = clamp(ctrl_cmd.low_speed, -max_speed, max_speed);
            ctrl_cmd.accel = param1;
            if (type_changed) {
                // 当前控制模式不是低速控制时, 才设置角度
                pid_angle.reset(); // 重置PID角度环
                planner.reset(feedback.speed);
                ctrl_cmd.angle = feedback.angle; // 使用当前角度为低速控制起始角度
            }
            break;
        case CtrlType::AngleCtrl:
            ctrl_cmd.angle = feedback.angle + wrap(value - feedback.angle);
            ctrl_cmd.speed = param1;
            ctrl_cmd.accel = param2;
            if (type_changed) {
                pid_angle.reset(); // 重置PID角度环
                planner.reset(feedback.angle);
            }
            break;
        case CtrlType::StepAngleCtrl:
            ctrl_cmd.step_angle = value;
            ctrl_cmd.speed = param1;
            ctrl_cmd.accel = param2;
            if (type_changed) {
                pid_angle.reset(); // 重置PID角度环
                planner.reset(feedback.angle);
                ctrl_cmd.angle = feedback.angle + ctrl_cmd.step_angle;
            } else {
                ctrl_cmd.angle += ctrl_cmd.step_angle;
            }
            break;
        case CtrlType::MitCtrl:
            ctrl_cmd.angle = value;
            ctrl_cmd.speed = param1;
            ctrl_cmd.kp = param2;
            ctrl_cmd.kd = param3;
            ctrl_cmd.current = param4;
        default:
            break;
    }
    ctrl_cmd.type = ctrl_type;
}

__attribute__((section(".ccmram_func")))
void QDriveExt::ctrl_isr() {
    if (!update_feedback()) return;

    if (is_started() || anticogging_calibrating) {
        switch (ctrl_cmd.type) {
            /**1.角度步进实现的低速控制**/
            case CtrlType::LowSpeedCtrl:
                ctrl_cmd.angle += planner(ctrl_cmd.low_speed, ctrl_cmd.accel) / ctrl_frequency;
                ctrl_angle(ctrl_cmd.angle);
                break;
            /**2.角度步进控制**/
            /**3.角度控制**/
            case CtrlType::StepAngleCtrl:
            case CtrlType::AngleCtrl:
                ctrl_angle(planner(ctrl_cmd.angle, ctrl_cmd.speed, ctrl_cmd.accel));
                break;
            /**4.速度控制**/
            case CtrlType::SpeedCtrl:
                ctrl_speed(planner(ctrl_cmd.speed, ctrl_cmd.accel));
                break;
            /**5.MIT模式**/
            case CtrlType::MitCtrl:
                ctrl_current(
                    wrap(ctrl_cmd.angle - feedback.angle) * ctrl_cmd.kp +
                    (ctrl_cmd.speed - feedback.speed) * ctrl_cmd.kd +
                    ctrl_cmd.current
                );
                break;
            /**6.电流控制**/
            case CtrlType::CurrentCtrl:
                ctrl_current(ctrl_cmd.current);
                break;
            case CtrlType::NoCtrl:
                break;
        }
    }
}

// 控制角度
__attribute__((section(".ccmram_func")))
void QDriveExt::ctrl_angle(float target_angle) {
    // 最小分辨率自动吸附
    if (abs(target_angle - feedback.angle) < angle_tolerance)
        target_angle = feedback.angle;
    pid_angle.set_target(target_angle);
    ctrl_speed(pid_angle.calc(feedback.angle));
}

// 控制速度
__attribute__((section(".ccmram_func")))
void QDriveExt::ctrl_speed(float target_speed) {
    /*限幅*/
    if (!isnan(max_speed)) target_speed = clamp(target_speed, -max_speed, max_speed);
    pid_speed.set_target(target_speed);
    ctrl_current(pid_speed.calc(feedback.speed));
}

// 控制电流
__attribute__((section(".ccmram_func")))
void QDriveExt::ctrl_current(float target_current) {
    /*限幅*/
    if (!isnan(max_current)) target_current = clamp(target_current, -max_current, max_current);
    /*齿槽转矩补偿*/
    if (anticogging_enabled && anticogging_calibrated && anticogging_calibrating) {
        const uint16_t index =
            static_cast<uint16_t>(feedback.angle * map_len * 0.5f * numbers::inv_pi_v<float> + 0.5f) % map_len;
        target_current += anticogging_map[index];
    }
    QDrive::ctrl(target_current);
}

__attribute__((section(".ccmram_func")))
bool QDriveExt::update_feedback() {
    QDRIVE_IRQ_MUTEX mutex;
    if (!is_enabled() || !is_calibrated()) {
        feedback.pre_angle = NAN;
        return false;
    }
    feedback.angle = get_angle();
    feedback.speed = get_speed();
    const float difference = feedback.pre_angle - feedback.angle;
    feedback.pre_angle = feedback.angle;
    float delta;
    if (difference > numbers::pi_v<float>) delta = -2 * numbers::pi_v<float>;
    else if (difference < -numbers::pi_v<float>) delta = 2 * numbers::pi_v<float>;
    else return true;
    if (ctrl_cmd.type == CtrlType::StepAngleCtrl || ctrl_cmd.type == CtrlType::AngleCtrl)
        planner.now += delta;
    if (ctrl_cmd.type == CtrlType::StepAngleCtrl || ctrl_cmd.type == CtrlType::AngleCtrl || ctrl_cmd.type ==
        CtrlType::LowSpeedCtrl)
        ctrl_cmd.angle += delta;
    return true;
}
