#ifndef KINEMATICS_H
#define KINEMATICS_H

#include <Arduino.h>
#include "Reg.h"

class kinematics
{
private:

    unsigned long _last_t = 0;
    float robot_x = 0.0;                     // Position X (meters)
    float robot_y = 0.0;                     // Position Y (meters)
    float robot_th = 0.0;                    // Orientation Theta (radians)
    
      // Robot _robot;
    // void _calRpm();
    /* data */
public:
    kinematics();
    // ~kinematics();
    void rpmUpdate();
    void vel_feedback();
    void update();
    Odom Odometry();
    rpm getRPM(float lx, float az);
    Velocities getVelocity(int32_t left, int32_t right);

};


#endif