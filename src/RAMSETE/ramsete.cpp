#include "../include/RAMSETE/ramsete.hpp"

ramsete::ramsete(MotorGroup& left_motors, MotorGroup& right_motors, double rpm_output, double kleft, double kright) : left_motors(left_motors), right_motors(right_motors){
    gear_ratio = rpm_output / 600;
    this->left_motors.set_vel_controller(lyapunov(kleft, left_motors.get_motor_consts()));
}