#include <Arduino.h>
#include "kinematics.h"

kinematics::kinematics(){
   
}


void kinematics::rpmUpdate(){

    Velocities _vel = CommandVel::get();
    Robot _robot = RobotInformation::get();
    rpm _rpm;
    // printf("Received CmdVel - Linear X: %.3f m/s, Angular Z: %.3f rad/s\n", _vel.linear_x, _vel.angular_z);
    // Differential drive kinematics
    float lx_per_min;
    float az_per_min;
    float tangential_vel;
    float x_rpm;
    float tan_rpm;

    lx_per_min = _vel.linear_x * 60.0; // Convert m/s to m/min
    az_per_min = _vel.angular_z * 60.0; // Convert rad/s to rad/min
    tangential_vel = az_per_min * (_robot.wheel_distance/2.0f); // v = ω * r, where r is half the distance between wheels

    x_rpm = lx_per_min / _robot.wheel_circumference; // Convert linear velocity to RPM
    tan_rpm = tangential_vel / _robot.wheel_circumference; // Convert tangential velocity to RPM
    
    _rpm.motor_left = x_rpm - tan_rpm; // Left wheel RPM
    _rpm.motor_right = x_rpm + tan_rpm; // Right wheel RPM

    // convert float RPM to int16_t for motor control, and also limit to max RPM
    _rpm.motor_left = max(min((int32_t)_rpm.motor_left, (int32_t)_robot.max_rpm), (int32_t)-_robot.max_rpm);
    _rpm.motor_right = max(min((int32_t)_rpm.motor_right, (int32_t)_robot.max_rpm), (int32_t)-_robot.max_rpm);
    // _rpm.motor_left = constrain((int32_t)_rpm.motor_left, (int32_t)-_robot.max_rpm, (int32_t)_robot.max_rpm);
    // _rpm.motor_right = constrain((int32_t)_rpm.motor_right, (int32_t)-_robot.max_rpm, (int32_t)_robot.max_rpm);
    RPM::set(
        _rpm.motor_left,
        _rpm.motor_right*(-1)
    );

}


void kinematics::vel_feedback(){
    Robot robot = RobotInformation::get();

    rpm motor_rpm = MotorRpm::get();

    float left_rps  =  (float)motor_rpm.motor_left  / 60.0f;
    float right_rps = -(float)motor_rpm.motor_right / 60.0f;  // negate to match convention

    float average_rps_x   = (left_rps + right_rps) / 2.0f;
    float average_rps_tan = (-left_rps + right_rps)  / 2.0f;

    Velocities feedback_vel;
    feedback_vel.linear_x  = average_rps_x   * robot.wheel_circumference;
    feedback_vel.angular_z = (average_rps_tan * robot.wheel_circumference) / (robot.wheel_distance / 2.0f);

    VelocitiesFeedback::set(feedback_vel.linear_x, feedback_vel.angular_z);
}

void kinematics::update(){
    vel_feedback();
    rpmUpdate();
}
Odom kinematics::Odometry(){
    Odom od;
    Velocities vel = VelocitiesFeedback::get();
    float lx = vel.linear_x;
    float az = vel.angular_z;

    // 1. Calculate time delta (dt)
    unsigned long cur_time = micros();
    float dt = (cur_time - _last_t)/1000000.0;
    _last_t = cur_time;

    // 2. Compute Compute position deltas based on heading orientation
    // Uses Runge-Kutta 2 integration for smoother trajectory computation
    float d_theta = az * dt;
    float d_distance = lx * dt;

    robot_x += d_distance * cos(robot_th + (d_theta/2.0));
    robot_y += d_distance * sin(robot_th + (d_theta/2.0));
    robot_th += d_theta;

    // Normalize theta to remain within [-PI, PI]
    if (robot_th > PI) robot_th -= 2.0 * PI;
    else if (robot_th < -PI) robot_th += 2.0 * PI;

    // 3. Convert heading angle (theta) to a 2D Quaternion (Z and W components)
    float q_z = sin(robot_th / 2.0);
    float q_w = cos(robot_th / 2.0);
    od.x = robot_x;
    od.y = robot_y;
    od.theta = robot_th;
    od.q_z = q_z;
    od.q_w = q_w;
    od.lx = lx;
    od.az = az;
    return od;
}

rpm kinematics::getRPM(float lx, float az){

    float linear_x = lx;
    float angular_z = az;

    Robot _robot = RobotInformation::get();
    rpm _rpm;
    // printf("Received CmdVel - Linear X: %.3f m/s, Angular Z: %.3f rad/s\n", _vel.linear_x, _vel.angular_z);
    // Differential drive kinematics
    float lx_per_min;
    float az_per_min;
    float tangential_vel;
    float x_rpm;
    float tan_rpm;

    lx_per_min = linear_x * 60.0; // Convert m/s to m/min
    az_per_min = angular_z * 60.0; // Convert rad/s to rad/min
    tangential_vel = az_per_min * (_robot.wheel_distance/2.0f); // v = ω * r, where r is half the distance between wheels

    x_rpm = lx_per_min / _robot.wheel_circumference; // Convert linear velocity to RPM
    tan_rpm = tangential_vel / _robot.wheel_circumference; // Convert tangential velocity to RPM
    
    _rpm.motor_left = x_rpm - tan_rpm; // Left wheel RPM
    _rpm.motor_right = x_rpm + tan_rpm; // Right wheel RPM

    // convert float RPM to int16_t for motor control, and also limit to max RPM
    _rpm.motor_left = max(min((int32_t)_rpm.motor_left, (int32_t)_robot.max_rpm), (int32_t)-_robot.max_rpm);
    _rpm.motor_right = -max(min((int32_t)_rpm.motor_right, (int32_t)_robot.max_rpm), (int32_t)-_robot.max_rpm);
    // _rpm.motor_left = constrain((int32_t)_rpm.motor_left, (int32_t)-_robot.max_rpm, (int32_t)_robot.max_rpm);
    // _rpm.motor_right = constrain((int32_t)_rpm.motor_right, (int32_t)-_robot.max_rpm, (int32_t)_robot.max_rpm);
    // RPM::set(
    //     _rpm.motor_left,
    //     _rpm.motor_right
    // );
    return _rpm;
}

Velocities kinematics::getVelocity(int32_t left, int32_t right){
    Robot robot = RobotInformation::get();

    // rpm motor_rpm = MotorRpm::get();

    float left_rps  =  (float)left  / 60.0f;
    float right_rps = -(float)right / 60.0f;  // negate to match convention

    float average_rps_x   = (left_rps + right_rps) / 2.0f;
    float average_rps_tan = (-left_rps + right_rps)  / 2.0f;

    Velocities feedback_vel;
    feedback_vel.linear_x  = average_rps_x   * robot.wheel_circumference;
    feedback_vel.angular_z = (average_rps_tan * robot.wheel_circumference) / (robot.wheel_distance / 2.0f);
    return feedback_vel;
    // VelocitiesFeedback::set(feedback_vel.linear_x, feedback_vel.angular_z);
}