#include "AC_BalanceControl.h"
#include <AP_HAL/AP_HAL.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#include <SRV_Channel/SRV_Channel.h>

#include "stdio.h"

extern const AP_HAL::HAL& hal;

namespace {

// BalanceCAN uses zero-based slots for motor IDs 1 through 4.
enum WheelSlot : uint8_t {
    REAR_LEFT = 0,
    REAR_RIGHT = 1,
    FRONT_LEFT = 2,
    FRONT_RIGHT = 3,
};

constexpr float SPEED_FEEDBACK_SCALE = 10000.0f;
constexpr int16_t MAX_CURRENT_COMMAND = 10000;
constexpr float MAX_FRONT_SPEED_TRIM = 0.25f;

int8_t motor_direction(int8_t direction)
{
    return (direction == -1 || direction == 1) ? direction : 0;
}

int16_t motor_current(float wheel_command, int8_t direction, int16_t dead_zone)
{
    // A positive wheel command moves the vehicle forward. Apply the motor's polarity last.
    const float scaled = wheel_command * MAX_CURRENT_COMMAND * direction;
    const int16_t current = int16_t(constrain_float(scaled, -MAX_CURRENT_COMMAND, MAX_CURRENT_COMMAND));
    if (current == 0) {
        return 0;
    }
    const int16_t compensated = current + (current > 0 ? dead_zone : -dead_zone);
    return constrain_int16(compensated, -MAX_CURRENT_COMMAND, MAX_CURRENT_COMMAND);
}

float match_front_speed(float side_command, float target_speed, const AP_BalanceCAN::MotorSpeed &feedback,
                        int8_t feedback_direction, float gain)
{
    if (!feedback.fresh || feedback_direction == 0 || gain <= 0.0f) {
        return side_command;
    }

    const float measured_speed = feedback.rpm * feedback_direction / SPEED_FEEDBACK_SCALE;
    // Limit the correction so it cannot reverse the side command or add torque at zero.
    const float limit = MIN(fabsf(side_command), MAX_FRONT_SPEED_TRIM);
    const float trim = constrain_float(gain * (target_speed - measured_speed), -limit, limit);
    return side_command + trim;
}

} // namespace

// 定义用于控制泵的GPIO引脚编号
// 注意: 选择一个可用的GPIO引脚，例如 55 对应 AUX5
// #define HAL_GPIO_PUMP_PIN 51  // 使用适合你硬件的GPIO引脚

// table of user settable parameters
const AP_Param::GroupInfo AC_BalanceControl::var_info[] = {

    AP_SUBGROUPINFO(_pid_angle, "ANG_", 1, AC_BalanceControl, AC_PID),

    AP_SUBGROUPINFO(_pid_speed, "SPD_", 2, AC_BalanceControl, AC_PID),

    AP_SUBGROUPINFO(_pid_turn, "TRN_", 3, AC_BalanceControl, AC_PID),

    AP_SUBGROUPINFO(_pid_roll, "ROL_", 4, AC_BalanceControl, AC_PID),

    AP_GROUPINFO("ZERO", 5, AC_BalanceControl, _zero_angle, AC_BALANCE_ZERO_ANGLE),

    AP_GROUPINFO("MAX_SPEED", 6, AC_BalanceControl, _max_speed, AC_BALANCE_MAX_SPEED),

    AP_GROUPINFO("T_SPD_MAX_X", 7, AC_BalanceControl, Target_MAX_Velocity_X, AC_BALANCE_TARGET_X_SPEED),

    AP_GROUPINFO("T_SPD_MAX_Z", 8, AC_BalanceControl, Target_MAX_Velocity_Z, AC_BALANCE_TARGET_Z_SPEED),

    AP_GROUPINFO("F_TAKE_A", 9, AC_BalanceControl, _take_off_acc, AC_BALANCE_TAKE_OFF_ACC),

    AP_GROUPINFO("F_LAND_A", 10, AC_BalanceControl, _landing_acc, AC_BALANCE_LANDING_ACC),

    AP_GROUPINFO("F_TAKE_T", 11, AC_BalanceControl, _take_off_thr, AC_BALANCE_TAKE_OFF_THR),

    AP_GROUPINFO("F_LAND_T", 12, AC_BalanceControl, _landing_thr, AC_BALANCE_LANDING_THR),

    // 喷雾舵机控制参数
    AP_GROUPINFO("SPY_MODE", 13, AC_BalanceControl, _spray_mode, 0),

    AP_GROUPINFO("SPY_CH", 14, AC_BalanceControl, _spray_ch, 10),

    AP_GROUPINFO("SPY_ANG", 15, AC_BalanceControl, _spray_angle, 45.0f),

    // @Param: DIR_RL
    // @DisplayName: Left rear wheel polarity
    // @Description: Converts vehicle-forward commands and motor speed feedback for CAN motor 1. Zero disables this wheel.
    // @Values: -1:Reversed,0:Disabled,1:Normal
    // @User: Advanced
    AP_GROUPINFO("DIR_RL", 16, AC_BalanceControl, _motor_dir_rear_left, 1),

    // @Param: DIR_RR
    // @DisplayName: Right rear wheel polarity
    // @Description: Converts vehicle-forward commands and motor speed feedback for CAN motor 2. Zero disables this wheel.
    // @Values: -1:Reversed,0:Disabled,1:Normal
    // @User: Advanced
    AP_GROUPINFO("DIR_RR", 17, AC_BalanceControl, _motor_dir_rear_right, -1),

    // @Param: DIR_FL
    // @DisplayName: Left front wheel polarity
    // @Description: Converts vehicle-forward commands for CAN motor 3. Defaults to disabled. Set during a wheels-off-ground check.
    // @Values: -1:Reversed,0:Disabled,1:Normal
    // @User: Advanced
    AP_GROUPINFO("DIR_FL", 18, AC_BalanceControl, _motor_dir_front_left, 0),

    // @Param: DIR_FR
    // @DisplayName: Right front wheel polarity
    // @Description: Converts vehicle-forward commands for CAN motor 4. Defaults to disabled. Set during a wheels-off-ground check.
    // @Values: -1:Reversed,0:Disabled,1:Normal
    // @User: Advanced
    AP_GROUPINFO("DIR_FR", 19, AC_BalanceControl, _motor_dir_front_right, 0),

    // @Param: FBK_FL
    // @DisplayName: Left front wheel speed feedback polarity
    // @Description: Choose the sign that makes CAN motor 3 speed positive when the wheel rolls forward. Zero disables this speed correction.
    // @Values: -1:Reversed,0:Disabled,1:Normal
    // @User: Advanced
    AP_GROUPINFO("FBK_FL", 20, AC_BalanceControl, _front_feedback_dir_left, 0),

    // @Param: FBK_FR
    // @DisplayName: Right front wheel speed feedback polarity
    // @Description: Choose the sign that makes CAN motor 4 speed positive when the wheel rolls forward. Zero disables this speed correction.
    // @Values: -1:Reversed,0:Disabled,1:Normal
    // @User: Advanced
    AP_GROUPINFO("FBK_FR", 21, AC_BalanceControl, _front_feedback_dir_right, 0),

    // @Param: FSPD_P
    // @DisplayName: Front wheel speed matching gain
    // @Description: Proportional correction to front wheel drive from the speed difference to its rear wheel. Zero disables both corrections.
    // @Range: 0 1
    // @User: Advanced
    AP_GROUPINFO("FSPD_P", 22, AC_BalanceControl, _front_speed_p, 0.25f),

    // AP_GROUPINFO("JOT_OFFSET_T", 13, AC_BalanceControl, Joint_Offset_B, AC_BALANCE_JOINT_OFS_B),

    // AP_GROUPINFO("JOT_SLOPE_T", 14, AC_BalanceControl, Joint_Slope_R, AC_BALANCE_JOINT_SLO_B),

    // AP_GROUPINFO("TAKE_OFF_ACC", 9, AC_BalanceControl, _take_off_acc, AC_BALANCE_TAKE_OFF_ACC),

    // AP_GROUPINFO("TAKE_OFF_THR", 10, AC_BalanceControl, _landing_acc, AC_BALANCE_LANDING_ACC),

    // AP_GROUPINFO("LANDING_ACC", 11, AC_BalanceControl, _take_off_thr, AC_BALANCE_TAKE_OFF_THR),

    // AP_GROUPINFO("LANDING_THR", 12, AC_BalanceControl, _landing_thr, AC_BALANCE_TAKE_OFF_THR),

    AP_GROUPEND
};

AC_BalanceControl::AC_BalanceControl(AP_Motors* motors, AP_AHRS_View* ahrs)
    : _pid_angle(AC_BALANCE_ANGLE_P, 0, AC_BALANCE_ANGLE_D, 0, 0, 0, 0, 0),
      _pid_speed(AC_BALANCE_SPEED_P, AC_BALANCE_SPEED_I, 0, 0, AC_BALANCE_SPEED_IMAX, 0, 0, 0),
      _pid_turn(AC_BALANCE_TURN_P, 0, AC_BALANCE_TURN_D, 0, 0, 0, 0, 0),
      _pid_roll(AC_BALANCE_ROLL_P, AC_BALANCE_ROLL_I, AC_BALANCE_ROLL_D, 0, AC_BALANCE_ROLL_IMAX, 0, 0, 0),
      _motors(motors),
      _ahrs(ahrs)
{
    AP_Param::setup_object_defaults(this, var_info);

    _dt = 1.0f / 200.0f;

    speed_low_pass_filter.set_cutoff_frequency(30.0f);
    speed_low_pass_filter.reset(0);

    _movement_x = moveFlag::none;
    _movement_z = moveFlag::none;

    balanceMode = BalanceMode::ground;

    stop_balance_control = false;

    force_stop_balance_control = false;
}

void AC_BalanceControl::init()
{
    balanceCAN = AP_BalanceCAN::get_singleton();
    // SRV_Channels::set_aux_channel_default(SRV_Channel::k_pump, CH_6);
    // // 初始化泵控制引脚为输出模式
    // hal.gpio->pinMode(HAL_GPIO_PUMP_PIN, HAL_GPIO_OUTPUT);
    // // 默认为低电平（泵关闭）
    // hal.gpio->write(HAL_GPIO_PUMP_PIN, 0);

    // 设置喷雾舵机行程范围（±_spray_angle 度），单位为 centi-degrees
    SRV_Channels::set_angle(SRV_Channel::k_scripting1, (uint16_t)(_spray_angle.get() * 100));
}

/**************************************************************************
Function: Vertical PD control
Input   : Angle:angle；Gyro：angular velocity
Output  : balance：Vertical control PWM
函数功能：直立PD控制
入口参数：Angle:角度；Gyro：角速度
返回  值：balance：直立控制PWM
**************************************************************************/
// float AC_BalanceControl::angle_controller(float Angle, float Gyro)
// {
//     // 求出平衡的角度中值 和机械相关
//     angle_bias = _zero_angle - Angle;

//     // 计算角速度误差
//     gyro_bias = 0.0f - Gyro;

//     // 计算平衡控制的电机PWM  PD控制   kp是P系数 kd是D系数
//     angle_out = _pid_angle.kP() * angle_bias + gyro_bias * _pid_angle.kD();

//     if (stop_balance_control || Flag_Stop || force_stop_balance_control) {
//         angle_out  = 0;
//         angle_bias = 0;
//         gyro_bias  = 0;
//     }

//     return angle_out;
// }

/**************************************************************************
Function: Speed PI control
Input   : encoder_left：Left wheel encoder reading；encoder_right：Right wheel encoder reading
Output  : Speed control PWM
函数功能：速度控制PWM
入口参数：encoder_left：左轮编码器读数；encoder_right：右轮编码器读数
返回  值：速度控制PWM
**************************************************************************/
float AC_BalanceControl::velocity_controller(float encoder_left, float encoder_right)
{
    //================遥控前进后退部分====================//
    encoder_movement = (float)_movement_x / 500.0f * Target_MAX_Velocity_X;

    //================速度PI控制器=====================//

    // 获取最新速度偏差=测量速度（左右编码器之和）- 目标速度
    encoder_error = encoder_movement - (encoder_left + encoder_right);
    //对速度偏差进行一阶低通滤波
    encoder_error_filter = speed_low_pass_filter.apply(encoder_error, _dt);
    //更新速度输出
    velocity_out = _pid_speed.update_all(0.0f, encoder_error_filter, _dt);

    if (stop_balance_control || Flag_Stop || force_stop_balance_control) {
        _pid_speed.reset_I();
        encoder_error        = 0;
        encoder_error_filter = 0;
        encoder_movement     = 0;
        velocity_out         = 0;
    }

    return velocity_out;
}
/**************************************************************************
Function: Turn control
Input   : Z-axis angular velocity
Output  : Turn control PWM
函数功能：转向控制
入口参数：Z轴陀螺仪
返回  值：转向控制PWM
**************************************************************************/
float AC_BalanceControl::turn_controller(float gyro)
{
    //===================遥控左右旋转部分=================//
    turn_target = (float)_movement_z / 500.0f * Target_MAX_Velocity_Z;

    //===================转向PD控制器=================//
    turn_out = turn_target * _pid_turn.kP() - gyro * _pid_turn.kD(); // 结合Z轴陀螺仪进行PD控制

    if (stop_balance_control || Flag_Stop || force_stop_balance_control) {
        turn_out    = 0;
        turn_target = 0;
    }

    return turn_out;
}

// void AC_BalanceControl::roll_controller(float roll, float gyro)
// {
//     if (_motors == nullptr) return;

//     if(fabsf((hal.rcin->read(CH_1)-1500)) < 20){
//         roll_target = 0.0f;
//     }else{
//         roll_target = (float)_movement_y / 500.0f * radians(60.0f);
//     }

//     roll_bias = roll_target - roll; 

//     roll_out = _pid_roll.kP() * roll_bias + _pid_roll.kD() * gyro;

//     _motors->set_roll_out(JT * roll_out); // -1 ~ 1
// }

// void AC_BalanceControl::hight_controller()
// {
//     if (_motors == nullptr) return;

//     float high_out;

//     high_out = (float)_movement_h / 500.0f * radians(30.0f);

//     _motors->set_high_out(JT * high_out); // -1 ~ 1
// }

void AC_BalanceControl::update(void)
{
    if (_motors == nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "_motors = nullptr");
        return;
    }

    if (balanceCAN == nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "balanceCAN = nullptr");
        return;
    }
    
    if (_ahrs == nullptr) {
        gcs().send_text(MAV_SEVERITY_WARNING, "_ahrs = nullptr");
        return;
    }

    pilot_control();
    force_stop_balance_control = hal.rcin->read(CH_8) > 1700;

    const int8_t rear_left_dir = motor_direction(_motor_dir_rear_left.get());
    const int8_t rear_right_dir = motor_direction(_motor_dir_rear_right.get());

    AP_BalanceCAN::MotorSpeed speeds[4];
    balanceCAN->getMotorSpeeds(speeds);
    const float rear_left_speed = rear_left_dir * speeds[REAR_LEFT].rpm / SPEED_FEEDBACK_SCALE;
    const float rear_right_speed = rear_right_dir * speeds[REAR_RIGHT].rpm / SPEED_FEEDBACK_SCALE;
    control_velocity = velocity_controller(rear_left_speed, rear_right_speed);
    control_turn = turn_controller(_ahrs->get_gyro_latest()[2]);

    const float left_command = control_velocity + control_turn;
    const float right_command = control_velocity - control_turn;
    // Rear feedback remains the vehicle speed reference. Each front wheel corrects against its side.
    const float front_gain = constrain_float(_front_speed_p.get(), 0.0f, 1.0f);
    const float left_gain = rear_left_dir != 0 && speeds[REAR_LEFT].fresh ? front_gain : 0.0f;
    const float right_gain = rear_right_dir != 0 && speeds[REAR_RIGHT].fresh ? front_gain : 0.0f;
    const float front_left_command = match_front_speed(left_command, rear_left_speed, speeds[FRONT_LEFT],
                                                       motor_direction(_front_feedback_dir_left.get()), left_gain);
    const float front_right_command = match_front_speed(right_command, rear_right_speed, speeds[FRONT_RIGHT],
                                                        motor_direction(_front_feedback_dir_right.get()), right_gain);
    int16_t currents[4]{};
    currents[REAR_LEFT] = motor_current(left_command, rear_left_dir, 100);
    currents[REAR_RIGHT] = motor_current(right_command, rear_right_dir, 60);
    currents[FRONT_LEFT] = motor_current(front_left_command, motor_direction(_motor_dir_front_left.get()), 0);
    currents[FRONT_RIGHT] = motor_current(front_right_command, motor_direction(_motor_dir_front_right.get()), 0);
    balanceCAN->setCurrents(currents);

    // 腿部滚转控制
    // roll_controller(angle_x, gyro_x);

    // 腿部高度控制
    // hight_controller();

    // 设置模式
    // set_control_mode();

    // 喷雾舵机控制
    spray_control();

    // 检查是否失控
    // if (Pick_Up(_ahrs->get_accel_ef().z, angle_y, balanceCAN->getSpeed(0), balanceCAN->getSpeed(1))) {
    //     Flag_Stop = true;
    // }

    // if (Put_Down(angle_y, balanceCAN->getSpeed(0), balanceCAN->getSpeed(1))) {
    //     Flag_Stop = false;
    // }

    // debug_info();
    // function_s();

    // if (hal.rcin->read(CH_9) > 1700) {         
    //     // 打开喷墨泵，输出高PWM
    //     SRV_Channels::set_output_pwm(SRV_Channel::k_pump, 1900);
    //     gcs().send_text(MAV_SEVERITY_INFO, "Pump: ON, RC9=%d", hal.rcin->read(CH_9));
    // } else { 
    //     // 关闭喷墨泵，输出低PWM
    //     SRV_Channels::set_output_pwm(SRV_Channel::k_pump, 1100);
    // }

    // if (hal.rcin->read(CH_9) > 1700) {         
    // // 打开喷墨泵，输出高电平
    //     hal.gpio->write(HAL_GPIO_PUMP_PIN, 1);  // 设置为高电平
    //     gcs().send_text(MAV_SEVERITY_INFO, "Pump: ON, RC9=%d", hal.rcin->read(CH_9));

    //     // 在GPIO切换后添加此代码
    //     bool pin_state = hal.gpio->read(HAL_GPIO_PUMP_PIN);
    //     gcs().send_text(MAV_SEVERITY_INFO, "GPIO %d state: %d", HAL_GPIO_PUMP_PIN, (int)pin_state);
    // } else { 
    // // 关闭喷墨泵，输出低电平
    // hal.gpio->write(HAL_GPIO_PUMP_PIN, 0);  // 设置为低电平
    // }


    // const auto timeus_start = AP_HAL::micros64();
    // if(cnt > 400){
    //     cnt = 0;
    //     gcs().send_text(MAV_SEVERITY_NOTICE, "######## Time = %lld ########", timeus);
    // }
    // check_Acceleration();
}

// void AC_BalanceControl::function_s()
// {
//     if (_motors == nullptr) return;

//     switch (balanceMode) {
//         case BalanceMode::ground:{
//             S_GF = 0.0f;
//             S_FG = 1.0f;
//             _motors->set_fac_out(S_GF);

//             // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");
//             // gcs().send_text(MAV_SEVERITY_NOTICE, "ground");
//             // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");

//             if ((hal.rcin->read(CH_7) > 1300) && (hal.rcin->read(CH_7) < 1700)) { // 通道7切换到二档，进入过渡模式
//                 balanceMode = BalanceMode::transition;
//             }
//             break;}

//         case BalanceMode::transition:{
//             int16_t T = hal.rcin->read(CH_3);
//             S_GF      = 1 / (1 + expf(-((T - Target_Offset_SGF_B) / Target_Slope_SGF_R)));     // 0 ~ 1
//             S_FG      = 1 - 1 / (1 + expf(-((T - Target_Offset_SFG_B) / Target_Slope_SFG_R))); // 0 ~ 1
//             _motors->set_fac_out(S_GF);

//             // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");
//             // gcs().send_text(MAV_SEVERITY_NOTICE, "transition");
//             // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");

//             if (hal.rcin->read(CH_7) > 1700) { // 通道7切换到3档，进入空中模式
//                 balanceMode = BalanceMode::aerial;
//             }

//             if ((hal.rcin->read(CH_7) < 1300) && (hal.rcin->read(CH_3) < 1200)) { // 防止无人机在空中的时候误切到地面模式直接掉落
//                 balanceMode = BalanceMode::ground;
//             }
//             break;}

//         case BalanceMode::aerial:{
//             S_GF = 1.0f;
//             S_FG = 0.0f;
//             _motors->set_fac_out(S_GF);

//             // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");
//             // gcs().send_text(MAV_SEVERITY_NOTICE, "aerial");
//             // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");

//             if ((hal.rcin->read(CH_7) > 1300) && (hal.rcin->read(CH_7) < 1700)) { // 通道7切换到2档，进入过渡模式，准备降落
//                 balanceMode = BalanceMode::transition;
//             }
//             break;}

//         default:
//             break;
//     }
// }

// void AC_BalanceControl::checkAcc_func(){
// uint32_t timems_start = AP_HAL::millis64();
// while((AP_HAL::millis64() - timems_start) > 2){
    
// }

// }

// void AC_BalanceControl::check_Acceleration(){
//     accelData =  _ahrs->get_accel_ef().z + 9.8f; //获取当前加速度值
//     int16_t T = hal.rcin->read(CH_3); //获取当前油门输入值
//     switch(balanceMode){
//         case BalanceMode::ground:{
//             S_GF = 1.0f; //飞行部分影响因子置1，正常
//             S_FG = 1.0f; //轮足电机影响因子置1，开启
//             JT = 1;      //关节舵机影响因子置1，开启
//             _motors->set_fac_out(JT);   //输出飞行部分影响因子，方便调用

//             if((fabsf(accelData) > _take_off_acc) && (hal.rcin->read(CH_3) > _take_off_thr) && (hal.rcin->read(CH_7) < 1500) && _motors->armed()){ //起飞检测
//             gcs().send_text(MAV_SEVERITY_NOTICE, "*************************************");
//             gcs().send_text(MAV_SEVERITY_NOTICE, "Balance_Copter is taking off, accel = %f", accelData);
//             gcs().send_text(MAV_SEVERITY_NOTICE, "*************************************");

//             S_GF = 1.0f;    //起飞，飞行部分影响因子置1
//             S_FG = 0.0f;    //轮足电机影响因子置0，关闭
//             JT = 0.0f;      //关节舵机影响因子置0，关闭
//             _motors->set_fac_out(JT);

//             balanceMode = BalanceMode::aerial; //进入飞行模式
//             }
//             break;
//         }

//         case BalanceMode::aerial:{
//             S_GF = 1.0f; 
//             S_FG = 0.0f;
//             if((hal.rcin->read(CH_3) < 1400) && (hal.rcin->read(CH_7) > 1500)){ //如果进入空地过渡且油门输入小于1300时
//                 JT   = 1 - 1 / (1 + expf(-((T - 1300) / 20))); //关节舵机影响因子为S形函数，随着油门量减少作用越来越强，以适应复杂地形
//             }
//             _motors->set_fac_out(JT);   

//             if((fabsf(accelData) > _landing_acc) && (hal.rcin->read(CH_3) < _landing_thr) && (hal.rcin->read(CH_7) > 1500) && alt_cm < 10){ //降落检测
//             gcs().send_text(MAV_SEVERITY_NOTICE, "*************************************");
//             gcs().send_text(MAV_SEVERITY_NOTICE, "Balance_Copter is landing, accel = %f", accelData);
//             gcs().send_text(MAV_SEVERITY_NOTICE, "*************************************");

//             S_GF = 1 / (1 + expf(-((T - 1200) / 20))); //成功落地后油门量会逐渐减小，避免由1到0的突变引入额外的扰动
//             S_FG = 1.0f;
//             JT   = 1.0F;
//             _motors->set_fac_out(JT);

//             balanceMode = BalanceMode::ground; //进入地面模式
//             }
//             break;
//         }

//         default:
//             break;
//     }
// }

// void AC_BalanceControl::check_Acceleration(){
//     accelData =  _ahrs->get_accel_ef().z + 9.8f;
//     if((fabsf(accelData) > 0.3) && (hal.rcin->read(CH_3) > 1200)){
//         gcs().send_text(MAV_SEVERITY_NOTICE, "*************************************");
//         gcs().send_text(MAV_SEVERITY_NOTICE, "Balance_Copter is running, accel = %f", accelData);
//         gcs().send_text(MAV_SEVERITY_NOTICE, "*************************************");

//         S_GF = 1.0f;
//         S_FG = 0.0f;
//         _motors->set_fac_out(S_GF);
//     }
//     // else{
//         // gcs().send_text(MAV_SEVERITY_NOTICE, "Balance_Copter no running");
//     // }
//     // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");
//     // gcs().send_text(MAV_SEVERITY_NOTICE, "Acceleration = %f", accelData);
//     // gcs().send_text(MAV_SEVERITY_NOTICE, "*****************");
// }

// void AC_BalanceControl::function_s()
// {
//     if (_motors == nullptr) return;

//     if (hal.rcin->read(CH_7) > 1700) {

//         int16_t T = hal.rcin->read(CH_3);

//         S_GF      = 1 / (1 + expf(-((T - Target_Offset_SGF_B) / Target_Slope_SGF_R)));     // 0 ~ 1
//         S_FG      = 1 - 1 / (1 + expf(-((T - Target_Offset_SFG_B) / Target_Slope_SFG_R))); // 0 ~ 1

//         _motors->set_fac_out(S_GF); // 输出S_GF因子，只有AP_MotorsTailsitter.cpp文件中要用到
//     } else {
//         S_GF = 1.0f;
//         S_FG = 1.0f;
//         _motors->set_fac_out(S_GF);
//     }
// }

// void AC_BalanceControl::set_control_mode(void)
// {
//     switch (balanceMode) {
//         case BalanceMode::ground:
//             if ((alt_cm < 10) && (hal.rcin->read(CH_8) < 1600)) {
//                 balanceMode = BalanceMode::balance_car;
//                 gcs().send_text(MAV_SEVERITY_NOTICE, "balance_car");
//             }
//             break;

//         case BalanceMode::balance_car:
//             if ((_motors->armed()) && (hal.rcin->read(CH_3) < 1550)) {
//                 balanceMode = BalanceMode::flying_with_balance;
//                 gcs().send_text(MAV_SEVERITY_NOTICE, "flying_with_balance");
//             }
//             break;

//         case BalanceMode::flying_with_balance:
//             if ((alt_cm >= 10) && (hal.rcin->read(CH_3) > 1500) && (hal.rcin->read(CH_8)) > 1600) {
//                 stop_balance_control = true;
//                 balanceMode          = BalanceMode::flying_without_balance;
//                 gcs().send_text(MAV_SEVERITY_NOTICE, "flying_without_balance");
//             }
//             break;

//         case BalanceMode::flying_without_balance:
//             // set_control_zeros();
//             // stop_balance_control = true;
//             if ((alt_cm < 10) && (hal.rcin->read(CH_3) < 1500)) {
//                 stop_balance_control = true;
//                 balanceMode          = BalanceMode::landing_ground_idle;
//                 gcs().send_text(MAV_SEVERITY_NOTICE, "landing_ground_idle");
//             }
//             break;

//         case BalanceMode::landing_ground_idle:
//             if ((alt_cm < 10) && (hal.rcin->read(CH_3) < 1500) && (hal.rcin->read(CH_8)) < 1600) {
//                 stop_balance_control = false;
//                 balanceMode          = BalanceMode::landing_finish;
//                 gcs().send_text(MAV_SEVERITY_NOTICE, "landing_finish");
//             }
//             break;

//         case BalanceMode::landing_finish:
//             if ((alt_cm < 8)) {
//                 balanceMode = BalanceMode::ground;
//                 gcs().send_text(MAV_SEVERITY_NOTICE, "ground");
//             }
//             break;

//         default:
//             break;
//     }
// }

void AC_BalanceControl::pilot_control()
{
    int16_t pwm_x = hal.rcin->read(CH_2) - 1500;
    int16_t pwm_z = hal.rcin->read(CH_4) - 1500;
    // int16_t pwm_y = hal.rcin->read(CH_1) - 1500;
    // int16_t pwm_h = hal.rcin->read(CH_6) - 1500;
    
    if (pwm_x < 50 && pwm_x > -50) {
        _movement_x = 0;
    } else if (abs(pwm_x) > 500) {
        _movement_x = 0;
    } else {
        _movement_x = pwm_x;
    }

    if (pwm_z < 50 && pwm_z > -50) {
        _movement_z = 0;
    } else if (abs(pwm_z) > 500) {
        _movement_z = 0;
    } else {
        _movement_z = pwm_z;
    }

    // if (pwm_y < 20 && pwm_y > -20) {
    //     _movement_y = 0;
    // } else if (abs(pwm_y) > 500) {
    //     _movement_y = 0;
    // } else {
    //     _movement_y = pwm_y;
    // }

    // if (pwm_h < 20 && pwm_h > -20) {
    //     _movement_h = 0;
    // } else if (abs(pwm_h) > 500) {
    //     _movement_h = 0;
    // } else {
    //     _movement_h = pwm_h;
    // }
}

/**************************************************************************
Function: Spray servo control
函数功能：喷雾舵机控制
说明    ：通过遥控器拨杆通道或旋钮通道控制舵机臂按压喷雾罐按钮
          _spray_mode = 0：关闭，舵机回到中位（不喷雾）
          _spray_mode = 1：拨杆控制，拨杆高位舵机旋转 +_spray_angle 度按压喷雾，
                           低位反向旋转 -_spray_angle 度复位
          _spray_mode = 2：旋钮控制，将旋钮通道 PWM 映射到 ±_spray_angle 度输出
**************************************************************************/
void AC_BalanceControl::spray_control()
{
    // 关闭喷雾功能：舵机保持中位
    if (_spray_mode.get() == 0) {
        SRV_Channels::set_output_scaled(SRV_Channel::k_scripting1, 0);
        return;
    }

    // 读取控制通道 PWM（通道号为 1-based，转换为 0-based 索引）
    uint8_t ch_idx = (uint8_t)(_spray_ch.get() - 1);
    if (ch_idx >= hal.rcin->num_channels()) {
        // 通道无效，舵机保持中位
        SRV_Channels::set_output_scaled(SRV_Channel::k_scripting1, 0);
        gcs().send_text(MAV_SEVERITY_WARNING, "Spray: invalid RC channel %d", (int)_spray_ch.get());
        return;
    }
    uint16_t pwm = hal.rcin->read(ch_idx);

    float angle_max = _spray_angle.get(); // 最大旋转角度（度）
    float out_deg   = 0.0f;               // 舵机输出角度（度）

    if (_spray_mode.get() == 1) {
        // 拨杆控制：高位按压，低位反向复位
        if (pwm >= 1500) {
            out_deg = angle_max;   // 高位：正向旋转按压喷雾按钮
        } else {
            out_deg = -angle_max;  // 低位：反向旋转相同角度复位
        }
    } else {
        // 旋钮控制：将 PWM 归一化到 [-1, 1] 后映射到 ±angle_max
        float norm = (float)((int16_t)pwm - 1500) / 500.0f;
        norm = constrain_float(norm, -1.0f, 1.0f);
        out_deg = norm * angle_max;
    }

    // 限幅并以 centi-degrees 输出到舵机
    out_deg = constrain_float(out_deg, -angle_max, angle_max);
    SRV_Channels::set_output_scaled(SRV_Channel::k_scripting1, (int16_t)(out_deg * 100.0f));

    // ---- 调试信息：仅在拨杆按压/复位状态发生变化时打印，避免刷屏 ----
    // 在GPIO/舵机输出切换后，读回实际下发的数值用于核对
    static bool last_pressed = false;
    bool        pressed      = (out_deg > 0.0f);
    if (_spray_mode.get() == 1 && pressed != last_pressed) {
        last_pressed = pressed;
        float readback = SRV_Channels::get_output_scaled(SRV_Channel::k_scripting1);
        gcs().send_text(MAV_SEVERITY_INFO, "Spray: %s, ch%d PWM=%u, out=%.1f",
                         pressed ? "PRESS" : "RESET", (int)_spray_ch.get(), pwm, readback);
    }
}

// void AC_BalanceControl::debug_info()
// {

//     // 调试用
//     static uint16_t cnt = 0;
//     cnt++;
//     if (cnt > 400) {
//         cnt = 0;
//         gcs().send_text(MAV_SEVERITY_NOTICE, "--------------------");
//         gcs().send_text(MAV_SEVERITY_NOTICE, "left_real_speed=%d", balanceCAN->getSpeed(0));
//         gcs().send_text(MAV_SEVERITY_NOTICE, "right_real_speed=%d", balanceCAN->getSpeed(1));
//         gcs().send_text(MAV_SEVERITY_NOTICE, "left_target_current=%d", balanceCAN->getCurrent(0));
//         gcs().send_text(MAV_SEVERITY_NOTICE, "right_target_current=%d", balanceCAN->getCurrent(1));
//         gcs().send_text(MAV_SEVERITY_NOTICE, "altok=%d, alt_cm=%f", alt_ok, alt_cm);
//         gcs().send_text(MAV_SEVERITY_NOTICE, "--------------------");
//     }
// }

/**************************************************************************
Function: Check whether the car is picked up
Input   : Acceleration：Z-axis acceleration；Angle：The angle of balance；encoder_left：Left encoder count；encoder_right：Right encoder count
Output  : 1：picked up  0：No action
函数功能：检测小车是否被拿起
入口参数：Acceleration：z轴加速度；Angle：平衡的角度；encoder_left：左编码器计数；encoder_right：右编码器计数
返回  值：1:小车被拿起  0：小车未被拿起
**************************************************************************/
// bool AC_BalanceControl::Pick_Up(float Acceleration, float Angle, int16_t encoder_left, int16_t encoder_right)
// {
//     static uint16_t flag, count0, count1, count2;
//     if (flag == 0) // 第一步
//     {
//         if ((abs(encoder_left) + abs(encoder_right)) < 100) // 条件1，小车接近静止
//             count0++;
//         else
//             count0 = 0;
//         if (count0 > 10) flag = 1, count0 = 0;
//     }
//     if (flag == 1) // 进入第二步
//     {
//         if (++count1 > (2 * 200)) count1 = 0, flag = 0;         // 超时不再等待2000ms，返回第一步
//         if ((Acceleration > 0.75) && ((fabsf(Angle) - 10) < 0)) // 条件2，小车是在0度附近被拿起
//             flag = 2;
//     }
//     if (flag == 2) // 第三步
//     {
//         if (++count2 > (1 * 200)) count2 = 0, flag = 0; // 超时不再等待1000ms
//         if (abs(encoder_left + encoder_right) > 15000)  // 条件3，小车的轮胎因为正反馈达到最大的转速
//         {
//             flag = 0;
//             return true; // 检测到小车被拿起
//         }
//     }
//     return false;
// }

/**************************************************************************
Function: Check whether the car is lowered
Input   : The angle of balance；Left encoder count；Right encoder count
Output  : 1：put down  0：No action
函数功能：检测小车是否被放下
入口参数：平衡角度；左编码器读数；右编码器读数
返回  值：1：小车放下   0：小车未放下
**************************************************************************/
// bool AC_BalanceControl::Put_Down(float Angle, int encoder_left, int encoder_right)
// {
//     static uint16_t flag, count;
//     if (Flag_Stop == false) // 防止误检
//         return 0;
//     if (flag == 0) {
//         if ((fabsf(Angle) - 20) < 0 && abs(encoder_left) == 0 && abs(encoder_right) == 0) // 条件1，小车是在0度附近的
//             flag = 1;
//     }
//     if (flag == 1) {
//         if (++count > 50) // 超时不再等待 500ms
//         {
//             count = 0;
//             flag  = 0;
//         }
//         if (abs(encoder_left) > 50 && abs(encoder_right) > 50) // 条件2，小车的轮胎在未上电的时候被人为转动
//         {
//             flag = 0;
//             return true; // 检测到小车被放下
//         }
//     }
//     return false;
// }
