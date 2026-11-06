#include "../include/RAMSETE/motor.hpp"

Motor::Motor(std::int8_t port, double output_rpm, motor_consts motor_constants, VC vel_controller) :
    pros::Motor(port, pros::v5::MotorGears::blue), 
    vel_controller(vel_controller), 
    gear_ratio(output_rpm / 600),
    motor_constants(motor_constants){
    
}

void Motor::move(std::uint8_t speed){
    pros::Motor::move(speed);
}

void Motor::move_voltage(double voltage){
    pros::Motor::move_voltage((std::uint32_t)(1000 * voltage));
}

MotorGroup::MotorGroup(std::vector<std::int8_t> port, double output_rpm, VC vel_controller) :
    pros::MotorGroup(port, pros::v5::MotorGears::blue), 
    vel_con(vel_controller), 
    gear_ratio(output_rpm / 600),
    motor_constants({.Kt = port.size() * 360 / M_PI / output_rpm, .Ke = 360 / M_PI / output_rpm, .Ra = 3.8}){
    
}

void MotorGroup::move(std::uint8_t speed){
    pros::MotorGroup::move(speed);
}

void MotorGroup::move_voltage(double voltage){
    pros::MotorGroup::move_voltage((std::uint32_t)(1000 * voltage));
}