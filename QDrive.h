/**
 * @file        QDrive.h
 * @brief       QDrive FOC驱动库
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-11-26
 * @version     V5.4.1
 * @note        此库为中间层库,与硬件完全解耦
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2024-7-3
 *		        v2.0.0修改于2024-7-10,添加d轴电流PID控制
 *		        V3.0.0修改于2025-4-12,中间漏了好多版本
 *		        V4.0.0修改于2025-5-4,添加CurrentSensor类,后将续从current_sensor中获取电流
 *		        V4.1.0修改于2025-5-5,重命名PolePairs为pole_pairs,添加电流偏置校准和相电阻测量,并在电角度校准时自动调整硬拖电压
 *		        V4.1.1修改于2025-5-6,校准相电流偏置前等待30ms,修复测量相电阻时忘记应用电流偏置校准导致相电阻测量误差的问题
 *		        V4.1.2修改于2025-5-6,优化操作逻辑,开始校准前清除已校准标志
 *		        V4.1.3修改于2025-5-6,更改校准函数名
 *		        V5.0.0修改于2025-6-26,调整initialize,enable,start三层实现逻辑细节
 *		        V5.0.0调整SetPhaseVoltage()参数顺序
 *		        V5.1.0修改于2025-7-3,修复calibrate()函数致命问题,重新调整init,enable,start三层实现逻辑细节,为后续无感算法铺路,调整更新电压函数接口名称
 *		        V5.2.0修改于2025-12-18,添加StepAngleCtrl控制模式,优化AngleCtrl控制模式下的角度环处理逻辑
 *		        V5.2.1修改于2025-12-29,修复使能后间隔小于1ms发送角度控制指令会导致当次指令异常的问题
 *		        V5.2.2修改于2026-1-25,更改角度模式和角度步进模式实现方式
 *		        V5.2.3修改于2026-3-29,修复角度控制0点时偶现的突发旋转一周的问题
 *		        V5.2.4修改于2026-5-2,修复低速模式下每发送一次控制指令都会顿一下的问题
 *		        V5.3.0修改于2026-5-30,添加校准异常检测,提高校准速度,优化校准效果添加校准异常检测,提高校准速度,优化校准效果
 *		        V5.3.1修改于2026-6-14,适配PID重构,修复若干问题
 *		        V5.3.2修改于2026-7-2,优化driver error检测方式,修复低速模式下停转的问题
 *		        V5.3.3修改于2026-7-9,修复高频角度控制时过零点偶现的抽搐问题
 *		        V5.3.4修改于2026-7-17,修复数据同步问题导致的控制指令异常
 *		        V5.3.5修改于2026-7-24,修复5.3.4引入的失能后不运行load_ctrl()导致控制失效的问题
 *		        V5.3.6修改于2026-8-11,SPWM改SVPWM
 *		        V5.3.7修改于2026-8-29,切换模式复位PID
 *		        V5.4.0修改于2026-8-29,添加编码器自校准
 *		        V5.4.1修改于2026-11-26,修改速度单位为rad/s,细化校准条件
 * @copyright   (c) 2026 QDrive
 */

#ifndef FOC_H
#define FOC_H

#include <cstdint>
#include <numbers>
#include "BLDC_Driver.h"
#include "CurrentSensor.h"
#include "Encoder.h"
#include "Filter.h"
#include "PID.h"

/**
 * @brief FOC句柄结构体
 */
class QDrive {
public:
    virtual ~QDrive() = default;

    enum class CalibrationStatus {
        Success = 0,
        Busy = 1,
        EnvironmentError = 2,
        VoltageError = 3,
        CurrentSensorError = 4,
        DriverError = 5,
        EncoderError = 6,
        OtherError = 0xFF
    };

    /**
     * @brief 初始化
     * @param pole_pairs 极对数
     * @param ctrl_frequency 控制频率,单位Hz
     * @param current_q_filter Q轴电流采样滤波器系数
     * @param current_d_filter D轴电流采样滤波器系数
     * @param speed_filter 速度滤波器系数
     * @param driver BLDC驱动
     * @param encoder 编码器驱动
     * @param current_sensor 电流传感器
     * @param pid_current_q Q轴电流PID
     * @param pid_current_d D轴电流PID
     */
    QDrive(const uint8_t pole_pairs, const uint16_t ctrl_frequency,
           Filter& current_q_filter, Filter& current_d_filter, Filter& speed_filter,
           BLDC_Driver& driver, Encoder& encoder, CurrentSensor& current_sensor,
           const PID& pid_current_q, const PID& pid_current_d) :
        pole_pairs(pole_pairs), ctrl_frequency(ctrl_frequency),
        pid_current_q(pid_current_q), pid_current_d(pid_current_d),
        bldc_driver(driver), bldc_encoder(encoder), current_sensor(current_sensor),
        current_q_filter(current_q_filter), current_d_filter(current_d_filter), speed_filter(speed_filter) {}

    QDrive(const QDrive&) = delete;
    QDrive& operator=(const QDrive&) = delete;

    [[nodiscard]] bool is_initialized() const { return initialized; } // 是否初始化
    [[nodiscard]] bool is_enabled() const { return enabled; }         // 是否使能
    [[nodiscard]] bool is_started() const { return started; }         // 是否启动
    [[nodiscard]] bool is_calibrated() const { return calibrated; }   // 是否校准

    [[nodiscard]] float get_speed() const { return speed; }     // 获取电机转速,单位rad/s
    [[nodiscard]] float get_angle() const { return angle; }     // 获取电机角度,单位rad
    [[nodiscard]] float get_current() const { return Iq; }      // 获取Q轴电流,单位A
    [[nodiscard]] float get_voltage() const { return voltage; } // 获取母线电压,单位V

    void init();
    void enable();
    void disable();
    void start();
    void stop();
    CalibrationStatus calibrate(); // 全部校准

    /**
     * @brief FOC控制设置函数
     * @param target_iq 目标电流
     */
    void ctrl(float target_iq);

    /**
     * @brief FOC电流闭环控制中断服务函数
     */
    void loop_ctrl();

    /**
     * @brief 更新母线电压,用于调整控制回路增益
     * @param new_voltage 母线电压,单位V
     */
    void update_voltage(float new_voltage);

    // 初始化配置项
    const uint8_t pole_pairs{};      // 极对数
    const uint16_t ctrl_frequency{}; // 控制频率,单位Hz

protected:
    // 校准参数
    bool encoder_direction{true};    // true if the encoder is in the same direction as the motor(Uq)
    float phase_resistance{NAN};     // 相电阻,单位Ω
    float phase_inductance{NAN};     // 相电感,单位H
    float zero_electric_angle{0};    // 电机零点电角度,单位rad
    float iu_offset{0};              // U相电流偏置, 单位A
    float iv_offset{0};              // V相电流偏置, 单位A
    volatile bool calibrated{false}; // 是否校准过

    static float wrap(float value, float min = -std::numbers::pi_v<float>, float max = std::numbers::pi_v<float>);

private:
    //PID类
    PID pid_current_q; // Q轴电流PID
    PID pid_current_d; // D轴电流PID

    BLDC_Driver& bldc_driver;      // 驱动器
    Encoder& bldc_encoder;         // 编码器
    CurrentSensor& current_sensor; // 电流传感器
    Filter& current_q_filter;      // Q轴电流低通滤波器
    Filter& current_d_filter;      // D轴电流低通滤波器
    Filter& speed_filter;          // 速度低通滤波器

    // 运行时参数
    float angle{0};            // 当前电机角度,单位rad
    float previous_angle{NAN}; // 上一轮电机角度,单位rad
    float electrical_angle{0}; // 当前电机电角度,单位rad
    float speed{0};            // 电机转速,单位rad/s
    volatile float voltage{1}; // 母线电压,单位V

    float Uu{0}; // U相电压
    float Uv{0}; // V相电压
    float Uw{0}; // W相电压
    float Ua{0}; // A轴电压
    float Ub{0}; // B轴电压
    float Uq{0}; // 切向电压
    float Ud{0}; // 法向电压

    float Iu{0}; // U相电流,单位A
    float Iv{0}; // V相电流,单位A
    float Iw{0}; // W相电流,单位A
    float Ia{0}; // A轴电流,单位A
    float Ib{0}; // B轴电流,单位A
    float Iq{0}; // Q轴电流,单位A
    float Id{0}; // D轴电流,单位A

    bool initialized{false};      // 是否初始化
    volatile bool enabled{false}; // 是否使能
    volatile bool started{false}; // 是否启动

    void update_current(float iu, float iv, float iw);
    void set_phase_voltage(float ud, float uq, float electrical_angle);

    float average_encoder_angle(int sample_count, int sample_delay = 0);

    virtual void angle_crossing(bool direction) {}                      // 角度穿越
    CalibrationStatus current_calibrate();                              // 电流偏置校准
    CalibrationStatus resistance_calibrate(float& voltage_align);       // 相电阻测量
    CalibrationStatus encoder_direction_calibrate(float voltage_align); // 编码器方向校准
    CalibrationStatus electric_angle_calibrate(float voltage_align);    // 电角度零点校准
    CalibrationStatus encoder_calibrate(float voltage_align);           // 编码器自校准
};

#endif //FOC_H
