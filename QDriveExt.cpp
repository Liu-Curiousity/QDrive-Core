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
    QDrive::stop();
    if (!is_started()) {
        pid_speed.reset();
        pid_angle.reset();
        ctrl_type = {CtrlType::CurrentCtrl, 0};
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

    ctrl({CtrlType::CurrentCtrl, 0}); // 释放电机
    anticogging_calibrating = true;   // 开始校准,即开始闭环控制
    QDRIVE_DELAY_MS(5);
    // 读取电角度零点校准后的电机角度,并确定补偿表开始索引
    auto index = static_cast<uint16_t>(get_angle() * numbers::inv_pi_v<float> * 0.5f * map_len);
    ctrl({CtrlType::AngleCtrl, numbers::pi_v<float> * 2 * index / map_len}); // 先定位到前一个点,并延时做准备
    QDRIVE_DELAY_MS(20);
    float angle_ = 0, iq_ = 0;
    // 采集初期几个点不可信任,多采集30个点将其覆盖
    for (int i = 0; i < map_len + 30; ++i) {
        index = (index + 1) % map_len;
        ctrl({CtrlType::AngleCtrl, numbers::pi_v<float> * 2 * index / map_len});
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
    ctrl({CtrlType::CurrentCtrl, 0}); // 释放电机
    anticogging_calibrating = false;  // 结束校准,即关闭闭环控制
    // 后处理:将补偿表平移到0点(应为正转校准时的Iq平均值大于0(需推动转子转动))
    const float anticogging_avg = accumulate(anticogging_map, anticogging_map + map_len, 0.0f) / map_len;
    for (int i = 0; i < map_len; ++i) {
        anticogging_map[i] -= anticogging_avg;
    }
    anticogging_calibrated = true;
    return CalibrationStatus::Success;
}

void QDriveExt::ctrl(CtrlType ctrl_type) {
    // 数据同步问题，必须先赋值value，再赋值type，否则被打断后会出问题
    pre_ctrl_type.value = ctrl_type.value;
    pre_ctrl_type.type = ctrl_type.type;
}

void QDriveExt::load_ctrl(const float angle) {
    if (pre_ctrl_type.type == CtrlType::NoCtrl) return;
    switch (pre_ctrl_type.type) {
        case CtrlType::LowSpeedCtrl:
            if (ctrl_type.type != pre_ctrl_type.type) {
                // 当前控制模式不是低速控制时, 才设置角度
                pid_angle.reset();           // 重置PID角度环
                pid_angle.set_target(angle); // 使用当前角度为低速控制起始角度
            }
            break;
        case CtrlType::StepAngleCtrl:
            if (ctrl_type.type != pre_ctrl_type.type) {
                pid_angle.reset(); // 重置PID角度环
                pid_angle.set_target(angle + pre_ctrl_type.value);
            } else {
                pid_angle.set_target(pid_angle.target + pre_ctrl_type.value);
            }
            break;
        case CtrlType::AngleCtrl:
            if (ctrl_type.type != pre_ctrl_type.type) pid_angle.reset(); // 重置PID角度环
            // 使电机始终沿差值小于pi的方向转动
            pid_angle.set_target(angle + wrap(pre_ctrl_type.value - angle, -numbers::pi_v<float>,
                                              numbers::pi_v<float>));
            break;
        case CtrlType::SpeedCtrl:
            if (ctrl_type.type != pre_ctrl_type.type) pid_speed.reset(); // 重置PID速度环
            if (pid_angle.output_limit_n && pid_angle.output_limit_p)
                pre_ctrl_type.value = clamp(pre_ctrl_type.value, pid_angle.output_limit_n.value(),
                                            pid_angle.output_limit_p.value()); // 限制最大速度
            pid_speed.set_target(pre_ctrl_type.value);
            break;
        case CtrlType::CurrentCtrl:
            if (pid_speed.output_limit_n && pid_speed.output_limit_p)
                pre_ctrl_type.value = clamp(pre_ctrl_type.value, pid_speed.output_limit_n.value(),
                                            pid_speed.output_limit_p.value()); // 限制最大电流
            target_iq = pre_ctrl_type.value;
            break;
        case CtrlType::NoCtrl:
            break;
    }
    ctrl_type = pre_ctrl_type;
    pre_ctrl_type = {.type = CtrlType::NoCtrl, .value = 0};
}

__attribute__((section(".ccmram_func")))
void QDriveExt::Ctrl_ISR() {
    static float PreviousAngle_ = get_angle();
    static float Angle_ = get_angle();
    if (!is_enabled()) return;
    if (!is_calibrated()) return;

    /*应用控制命令*/
    load_ctrl(Angle_);
    Angle_ = get_angle();
    if (is_started() || anticogging_calibrating) {
        switch (ctrl_type.type) {
            /**1.角度步进实现的低速控制**/
            case CtrlType::LowSpeedCtrl:
                pid_angle.set_target(pid_angle.target + ctrl_type.value / ctrl_frequency);
            /**2.角度、角度步进控制**/
            case CtrlType::AngleCtrl:
            case CtrlType::StepAngleCtrl:
                if (PreviousAngle_ - Angle_ > numbers::pi_v<float>) {
                    pid_angle.target -= 2 * numbers::pi_v<float>;
                } else if (PreviousAngle_ - Angle_ < -numbers::pi_v<float>) {
                    pid_angle.target += 2 * numbers::pi_v<float>;
                }
                if ((ctrl_type.type != CtrlType::LowSpeedCtrl || ctrl_type.value == 0) && // 利用C/C++短路机制
                    abs(pid_angle.target - Angle_) < angle_tolerance)
                    pid_angle.target = Angle_;
                pid_speed.set_target(pid_angle.calc(Angle_));
            /**3.速度控制**/
            case CtrlType::SpeedCtrl:
                target_iq = pid_speed.calc(get_speed());
            /**4.电流控制**/
            case CtrlType::CurrentCtrl:
                /*齿槽转矩补偿*/
                if (anticogging_enabled && anticogging_calibrated && anticogging_calibrating) {
                    const uint16_t index =
                        static_cast<uint16_t>(Angle_ * map_len * 0.5f * numbers::inv_pi_v<float> + 0.5f) % map_len;
                    QDrive::ctrl(target_iq + anticogging_map[index]);
                } else {
                    QDrive::ctrl(target_iq);
                }
                break;
            case CtrlType::NoCtrl:
                break;
        }
    }
    PreviousAngle_ = Angle_;
}
