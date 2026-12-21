/**
 * @file        QDrive.cpp
 * @brief       QDrive FOC驱动库
 * @details
 * @author      Liu-Curiousity (2675794963@qq.com)
 * @date        2026-12-21
 * @version     V6.1.0
 * @note        此库为中间层库,与硬件完全解耦
 * @warning
 * @par         历史版本:
 *		        V1.0.0创建于2024-7-3
 *		        v2.0.0修改于2024-7-10,添加d轴电流PID控制
 *		        V3.0.0修改于2025-4-12,中间漏了好多版本
 *		        V4.0.0修改于2025-5-4,添加CurrentSensor类,后将续从current_sensor中获取电流
 *		        V4.1.0修改于2025-5-5,重命名PolePairs为pole_pairs,添加电流偏置校准和线电阻测量,并在电角度校准时自动调整硬拖电压
 *		        V4.1.1修改于2025-5-6,校准相电流偏置前等待30ms,修复测量线电阻时忘记应用电流偏置校准导致线电阻测量误差的问题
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
 *		        V6.0.0修改于2026-12-2,抽离外围业务,仅保留电流环核心逻辑
 *		        V6.1.0修改于2026-12-21,电流环pid参数自整定
 * @copyright   (c) 2026 QDrive
 */

#include <algorithm>
#include <numbers>
#include <cmath>
#include "QDrive.h"
#include "QDrive_cfg.h"

using namespace std;

namespace {
    constexpr float MODULATION_LIMIT = 0.985f;
}

QDrive::QDrive(const uint8_t pole_pairs, const uint16_t ctrl_frequency,
               Filter& current_q_filter, Filter& current_d_filter, Filter& speed_filter,
               BLDC_Driver& driver, Encoder& encoder, CurrentSensor& current_sensor,
               const float current_bandwidth) :
    pole_pairs(pole_pairs), ctrl_frequency(ctrl_frequency),
    pid_current_q(PID::delta_type, 0, 0, 0, 1.0f / ctrl_frequency, INFINITY, -INFINITY, 1.0f, -1.0f),
    pid_current_d(pid_current_q),
    bldc_driver(driver), bldc_encoder(encoder), current_sensor(current_sensor),
    current_q_filter(current_q_filter), current_d_filter(current_d_filter), speed_filter(speed_filter) {
    set_current_bandwidth(current_bandwidth);
}

void QDrive::set_current_bandwidth(const float bandwidth) {
    constexpr float PHASE_INDUCTANCE = FOC_LINE_INDUCTANCE * 0.5e-3f; // mH 转 H
    constexpr float PHASE_RESISTANCE = FOC_LINE_RESISTANCE * 0.5f;
    const float omega = 2.0f * numbers::pi_v<float> * bandwidth;
    const float kp = omega * PHASE_INDUCTANCE;
    const float ki = omega * PHASE_RESISTANCE;

    current_bandwidth = bandwidth;
    pid_current_q.kp = pid_current_d.kp = kp;
    pid_current_q.ki = pid_current_d.ki = ki;
}

float QDrive::wrap(float value, const float min, const float max) {
    value = std::fmod(value - min, max - min);
    return value < 0 ? value + max : value + min;
}

void QDrive::init() {
    // 1.初始化BLDC驱动
    if (!bldc_driver.initialized)
        bldc_driver.init();
    // 2.初始化编码器
    if (!bldc_encoder.initialized)
        bldc_encoder.init();
    // 3.初始化电流传感器
    if (!current_sensor.initialized) {
        current_sensor.init();
        current_sensor.set_offset(-iu_offset, -iv_offset, -iw_offset);
    }
    // 4.完成初始化
    initialized = true;
}

void QDrive::enable() {
    if (!initialized) return; // 如果没有初始化,则不能使能
    //1.启动BLDC驱动
    if (!bldc_driver.enabled) {
        bldc_driver.enable();
        bldc_driver.set_duty(0, 0, 0);
    }
    //2.启动编码器
    if (!bldc_encoder.enabled)
        bldc_encoder.enable();
    // 3.启动电流传感器
    if (!current_sensor.enabled)
        current_sensor.enable();
    enabled = true;
}

void QDrive::disable() {
    enabled = false;
    stop();
    //1.关闭BLDC驱动
    if (bldc_driver.enabled) {
        bldc_driver.set_duty(0, 0, 0);
        bldc_driver.disable();
    }
    //2.关闭编码器
    if (bldc_encoder.enabled)
        bldc_encoder.disable();
}

void QDrive::start() {
    if (enabled && calibrated) started = true;
}

void QDrive::stop() {
    started = false;
    pid_current_d.reset();
    pid_current_q.reset();
}

auto QDrive::calibrate() -> CalibrationStatus {
    if (!enabled) return CalibrationStatus::EnvironmentError; // 如果没有使能,则不能校准
    if (started) return CalibrationStatus::Busy;              // 如果已经启动,则不能校准
    calibrated = false;
    float voltage_align{0};

    auto status = current_calibrate();
    if (status != CalibrationStatus::Success) return status;
    status = resistance_calibrate(voltage_align);
    if (status != CalibrationStatus::Success) return status;
    status = encoder_direction_calibrate(voltage_align);
    if (status != CalibrationStatus::Success) return status;
    status = electric_angle_calibrate(voltage_align);
    if (status != CalibrationStatus::Success) return status;
    status = encoder_calibrate(voltage_align);
    if (status != CalibrationStatus::Success) return status;

    calibrated = true;
    return CalibrationStatus::Success;
}

auto QDrive::current_calibrate() -> CalibrationStatus {
    constexpr int SAMPLE_COUNT = 200;
    constexpr float MAX_OFFSET_CURRENT = FOC_MAX_CURRENT * 0.1f;

    set_phase_voltage(0, 0, 0); // 设置电压为0
    current_sensor.set_offset(0, 0, 0);
    iu_offset = 0, iv_offset = 0, iw_offset = 0;
    QDRIVE_DELAY_MS(30);
    for (int i = 0; i < SAMPLE_COUNT; ++i) {
        // 读取电流值,200次平均
        iu_offset += current_sensor.iu / SAMPLE_COUNT;
        iv_offset += current_sensor.iv / SAMPLE_COUNT;
        QDRIVE_DELAY_MS(1);
    }
    iw_offset = -iu_offset - iv_offset;
    bldc_driver.set_duty(0, 0, 0);

    if (abs(iu_offset) > MAX_OFFSET_CURRENT || abs(iv_offset) > MAX_OFFSET_CURRENT)
        return CalibrationStatus::CurrentSensorError;
    current_sensor.set_offset(-iu_offset, -iv_offset, -iw_offset);
    return CalibrationStatus::Success;
}

auto QDrive::resistance_calibrate(float& voltage_align) -> CalibrationStatus {
    constexpr int SAMPLE_COUNT = 100;
    constexpr float MAX_DUTY = 0.8f;
    constexpr float TARGET_CURRENT = min(FOC_MAX_CURRENT * 0.9f, 1.5f);
    const float *currents[]{&current_sensor.iu, &current_sensor.iv, &current_sensor.iw};
    float resistance_sum = 0;
    float phase_duty = 0;

    bldc_driver.set_duty(0, 0, 0);
    for (int phase = 2; phase >= 0; --phase) {
        float duty[3]{};
        // 升压直到达到目标电流或达到最大占空比
        for (phase_duty = 0; phase_duty < MAX_DUTY && *currents[phase] < TARGET_CURRENT;) {
            phase_duty += 0.001f;
            duty[phase] = phase_duty;
            bldc_driver.set_duty(duty[0], duty[1], duty[2]);
            QDRIVE_DELAY_MS(1);
        }
        // 单相加压、另两相并联回流，等效电阻为线电阻的 3/4
        float current_sum = 0;
        for (int i = 0; i < SAMPLE_COUNT; ++i) {
            current_sum += *currents[phase];
            QDRIVE_DELAY_MS(1);
        }
        const float resistance = phase_duty * voltage * SAMPLE_COUNT / (current_sum * 0.75f);
        // 检测：线电阻异常(短路 < 0.1Ω 或开路 > 100Ω), 或与理论值相差过大
        if (!(resistance >= 0.1f && resistance <= 100.0f && abs(resistance - FOC_LINE_RESISTANCE) <= 3)) {
            bldc_driver.set_duty(0, 0, 0);
            return CalibrationStatus::DriverError; // 电机接线异常
        }
        resistance_sum += resistance;
    }
    bldc_driver.set_duty(0, 0, 0);
    voltage_align = clamp(phase_duty / 0.75f, -1.0f, 1.0f);
    return CalibrationStatus::Success;
}

float QDrive::average_encoder_angle(const int sample_count, const int sample_delay) {
    float mean = 0;
    for (int i = 0; i < sample_count; ++i) {
        mean += wrap(bldc_encoder.get_angle() - mean) / (i + 1);
        if (sample_delay)
            QDRIVE_DELAY_MS(sample_delay);
    }
    return mean;
}

auto QDrive::encoder_direction_calibrate(const float voltage_align) -> CalibrationStatus {
    constexpr int SAMPLE_COUNT = 100;

    set_phase_voltage(voltage_align * 0.6f, 0, 0);
    QDRIVE_DELAY_MS(SAMPLE_COUNT);
    const float begin_angle = average_encoder_angle(SAMPLE_COUNT);
    // 按q轴正方向硬拖2pi电角度
    for (int i = 0; i < 3 * SAMPLE_COUNT; ++i) {
        const float angle = 2 * numbers::pi_v<float> * i / (3 * SAMPLE_COUNT);
        set_phase_voltage(voltage_align * 0.6f, 0, angle);
        QDRIVE_DELAY_MS(1);
    }
    const float end_angle = average_encoder_angle(SAMPLE_COUNT);
    bldc_driver.set_duty(0, 0, 0); // 停止电机
    encoder_direction = wrap(end_angle - begin_angle) > 0;
    return CalibrationStatus::Success;
}

auto QDrive::electric_angle_calibrate(const float voltage_align) -> CalibrationStatus {
    constexpr int SAMPLE_COUNT = 200;

    float sum_offset_angle = 0;
    float prev_offset = 0;
    const float max_allowed_offset_drift = 2 * numbers::pi_v<float> / pole_pairs * 0.3f; // 允许的零点偏差

    for (int i = 0; i < pole_pairs; ++i) {
        // 按q轴正方向硬拖2pi电角度
        for (int j = 0; j < SAMPLE_COUNT; ++j) {
            const float angle = 2 * numbers::pi_v<float> * j / SAMPLE_COUNT;
            set_phase_voltage(voltage_align * 0.6f, 0, angle);
            QDRIVE_DELAY_MS(1);
        }
        set_phase_voltage(voltage_align, 0, 0);
        const float angle = average_encoder_angle(SAMPLE_COUNT, 1);
        float pole_offset = encoder_direction ? 2 * numbers::pi_v<float> - angle : angle;
        // 检测：每次转动角度正常,没有堵转
        if (i > 0) {
            const float angle_diff = wrap(pole_offset - prev_offset);
            if (abs(angle_diff + 2 * numbers::pi_v<float> / pole_pairs) > max_allowed_offset_drift) {
                bldc_driver.set_duty(0, 0, 0);
                return CalibrationStatus::EncoderError; // 编码器测量不稳定
            }
            pole_offset = prev_offset + angle_diff;
        }
        prev_offset = pole_offset;
        sum_offset_angle += pole_offset;
    }
    bldc_driver.set_duty(0, 0, 0);
    zero_electric_angle = (sum_offset_angle - numbers::pi_v<float> * (pole_pairs - 1)) / pole_pairs;
    zero_electric_angle = round(zero_electric_angle / bldc_encoder.resolution) * bldc_encoder.resolution;

    return CalibrationStatus::Success;
}

auto QDrive::encoder_calibrate(const float voltage_align) -> CalibrationStatus {
    bldc_encoder.disable();
    bldc_encoder.start_calibrate();
    Encoder::CalibrateStatus encoder_calibrate_status{};
    for (uint32_t ramp = 1, i = 0; i < 25 * pole_pairs * 3000; i += ramp) {
        const float angle = i % 3000 / 3000.0f * 2 * numbers::pi_v<float>;
        set_phase_voltage(voltage_align * 0.8f, 0, angle);
        encoder_calibrate_status = bldc_encoder.calibrate_status();
        if (encoder_calibrate_status != Encoder::CalibrateStatus::InProgress) {
            ramp--;
            if (ramp == 0) break;
        } else if (ramp < 200) {
            ramp++;
        }
        QDRIVE_DELAY_MS(1);
    }
    bldc_driver.set_duty(0, 0, 0);
    bldc_encoder.stop_calibrate();
    bldc_encoder.enable(); // 重启编码器
    QDRIVE_DELAY_MS(10);

    if (encoder_calibrate_status != Encoder::Success)
        return CalibrationStatus::EncoderError;
    return CalibrationStatus::Success;
}

/**
 * @brief FOC电流变换
 * @param iu U相电流
 * @param iv V相电流
 * @param iw W相电流
 */
__attribute__((section(".ccmram_func")))
void QDrive::update_current(const float iu, const float iv, const float iw) {
    /**1.保存电流值**/
    Iu = iu;
    Iv = iv;
    Iw = iw;

    /**2.克拉克变换**/
    Ia = Iu;
    Ib = (Iu + 2 * Iv) * numbers::inv_sqrt3_v<float>;

    /**3.帕克变换**/
    const float cos_angle = cosf(electrical_angle);
    const float sin_angle = sinf(electrical_angle);
    Iq = current_q_filter(Ib * cos_angle - Ia * sin_angle);
    Id = current_d_filter(Ib * sin_angle + Ia * cos_angle);
}

/**
 * @brief FOC控制函数
 * @param ud 法向力矩,必须在0~1之间!
 * @param uq 切向力矩,必须在0~1之间!
 * @param electrical_angle 电机电角度,单位弧度
 */
__attribute__((section(".ccmram_func"), noclone))
void QDrive::set_phase_voltage(float ud, float uq, const float electrical_angle) {
    if (const float u_join_2 = ud * ud + uq * uq; u_join_2 > 1.0f) {
        const float scale = 1.0f / sqrt(u_join_2);
        ud *= scale;
        uq *= scale;
    }
    // Uu,Uv,Uw不能设置到最大值1,为了防止电流采样时候MOS对电机有驱动,影响采样
    // 表现为某一相Ux=0时候(堵转测试),电流采样值偶尔出现尖峰,电机异常抽搐

    /**1.保存电压值**/
    Ud = ud * MODULATION_LIMIT;
    Uq = uq * MODULATION_LIMIT;

    /**2.帕克逆变换**/
    const float cos_angle = cosf(electrical_angle);
    const float sin_angle = sinf(electrical_angle);
    Ua = (-Uq * sin_angle + Ud * cos_angle) * 0.5f; // 除以2将Ua范围限制在[-0.5,0.5],使后续Uu,Uv,Uw范围在[0,1]
    Ub = (Uq * cos_angle + Ud * sin_angle) * 0.5f;  // 除以2将Ub范围限制在[-0.5,0.5],使后续Uu,Uv,Uw范围在[0,1]

    /**3.克拉克逆变换**/
    float Uu_ = Ua; //加0.5使得Uu均值为0.5,在[0,1]之间变化
    float Uv_ = -Ua * 0.5f + Ub * numbers::sqrt3_v<float> * 0.5f;

    // 原公式:
    // Uw = -Ua * 0.5f - Ub * M_SQRT3_F * 0.5f;
    // 使用Uu,Uv计算得来,减少运算量(其实运算量大头在sin和cos):
    float Uw_ = -Uu_ - Uv_;

    /**4.SPWM转SVPWM(三角波注入法)**/
    const float U0 = (max({Uu_, Uv_, Uw_}) + min({Uu_, Uv_, Uw_})) * 0.5f;
    Uu = (Uu_ - U0) * numbers::inv_sqrt3_v<float> * 2 + 0.5f;
    Uv = (Uv_ - U0) * numbers::inv_sqrt3_v<float> * 2 + 0.5f;
    Uw = (Uw_ - U0) * numbers::inv_sqrt3_v<float> * 2 + 0.5f;

    /**5.设置驱动器占空比**/
    bldc_driver.set_duty(Uu, Uv, Uw);
}

void QDrive::update_voltage(const float new_voltage) {
    if (!std::isfinite(new_voltage) || new_voltage <= 0) return;
    voltage = new_voltage;
    // SVPWM 满调制对应的相电压幅值为母线电压的 MODULATION_LIMIT / √3。
    const float gain = (numbers::sqrt3_v<float> / MODULATION_LIMIT) / voltage;
    pid_current_q.set_gain(gain);
    pid_current_d.set_gain(gain);
}

void QDrive::ctrl(const float target_iq) {
    pid_current_q.set_target(target_iq);
}

/*CCMRAM加速运行*/
__attribute__((section(".ccmram_func")))
void QDrive::loop_ctrl() {
    // 如果没有使能和校准,则不能运行
    if (!enabled || !calibrated) {
        previous_angle = NAN;
        return;
    }

    /**1.读取编码器角度**/
    angle = wrap(encoder_direction ?
                 zero_electric_angle + bldc_encoder.get_angle() :
                 zero_electric_angle - bldc_encoder.get_angle());
    electrical_angle = wrap(angle * pole_pairs);

    /**2.计算转速**/
    if (!isfinite(previous_angle)) previous_angle = angle;
    speed = speed_filter(wrap(angle - previous_angle) * ctrl_frequency);
    previous_angle = angle;

    /**3.电流变换**/
    update_current(current_sensor.iu, current_sensor.iv, current_sensor.iw);

    float ud = 0, uq = 0;
    if (started) {
        /**4.电流闭环控制**/
        ud = pid_current_d.calc(Id);
        uq = pid_current_q.calc(Iq);
    }
    set_phase_voltage(ud, uq, electrical_angle);
}
