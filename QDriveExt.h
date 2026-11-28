/**
 * @file        QDriveExt.h
 * @brief       QD4310电机控制库
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-11-25
 * @version     V1.4.1
 * @note
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2025-12-28, 将FOC非核心功能剥离,使用QD4310类集FOC实现解耦
 * @copyright   (c) 2026 QDrive
 */

#pragma once

#include "QDrive.h"
#include "main.h"

class QDriveExt : public QDrive {
public:
    enum ErrorCode : uint8_t {
        NoError = 0b0000'0000,
        CalibrationError = 0b0000'0001,
        VoltageError = 0b0000'0010,
        TimeoutError = 0b0000'0100,
        TemperatureError = 0b0000'1000,
    } error_code = NoError;

    struct CtrlType {
        enum Type {
            CurrentCtrl = 0,
            SpeedCtrl = 1,
            AngleCtrl = 2,
            StepAngleCtrl = 3,
            LowSpeedCtrl = 4,
            MitCtrl = 5,
            NoCtrl = 0xFF,
        } type = NoCtrl;

        float value;
    };

    /**
     * @brief 初始化
     * @param pole_pairs 极对数
     * @param ctrl_frequency 控制频率,用于计算转速
     * @param current_ctrl_frequency 电流控制频率,单位Hz
     * @param current_q_filter Q轴电流采样滤波器系数
     * @param current_d_filter D轴电流采样滤波器系数
     * @param speed_filter 速度滤波器系数
     * @param driver BLDC驱动
     * @param encoder 编码器驱动
     * @param current_sensor 电流传感器
     * @param pid_current_q Q轴电流PID
     * @param pid_current_d D轴电流PID
     * @param pid_speed 速度PID
     * @param pid_angle 角度PID
     */
    QDriveExt(const uint8_t pole_pairs, const uint16_t ctrl_frequency, const uint16_t current_ctrl_frequency,
              Filter& current_q_filter, Filter& current_d_filter, Filter& speed_filter,
              BLDC_Driver& driver, Encoder& encoder, CurrentSensor& current_sensor,
              const PID& pid_current_q, const PID& pid_current_d, const PID& pid_speed, const PID& pid_angle) :
        QDrive(pole_pairs, current_ctrl_frequency, current_q_filter, current_d_filter, speed_filter,
               driver, encoder, current_sensor, pid_current_q, pid_current_d),
        ctrl_frequency(ctrl_frequency), pid_speed(pid_speed), pid_angle(pid_angle),
        angle_tolerance(encoder.resolution * 0.5f) {
        anticogging_map = new float[map_len]{};
    }

    ~QDriveExt() {
        delete[] anticogging_map;
    }

    [[nodiscard]] CtrlType::Type get_ctrl_type() const { return ctrl_type.type; } // 获取控制模式

    bool stop();
    CalibrationStatus anticogging_calibrate();

    /**
     * @brief QD4310控制设置函数
     * @param ctrl_type 控制类型
     * @return 设置成功返回true,失败返回false
     */
    void ctrl(CtrlType ctrl_type);

    /**
     * @brief FOC控制(速度环、角度环)中断服务函数
     */
    void Ctrl_ISR();

    const uint16_t ctrl_frequency{}; // 控制频率,单位Hz

    bool anticogging_enabled{false};    // 是否开启齿槽转矩补偿
    bool anticogging_calibrated{false}; // 是否校准过齿槽转矩

protected:
    PID pid_speed; // 速度PID
    PID pid_angle; // 角度PID

    static constexpr uint16_t map_len{2000}; // 齿槽转矩校准点数
    float *anticogging_map{};                // 齿槽转矩补偿表
    bool anticogging_calibrating{false};     // 齿槽转矩是否正在校准

private:
    CtrlType ctrl_type{};     // 控制量
    CtrlType pre_ctrl_type{}; // 控制量

    // 运行中间变量
    float target_iq{0};
    float target_speed{0};
    float target_angle{0};

    float max_current{1.65};
    float max_speed{1000};

    const float angle_tolerance;

    void load_ctrl(float angle);
};
