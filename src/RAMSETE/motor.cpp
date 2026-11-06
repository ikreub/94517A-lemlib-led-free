#include "../include/RAMSETE/motor.hpp"

Motor::Motor(std::int8_t port, double output_rpm, function<double, double, double, double, std::uint32_t> vel_controller) :
    pros::Motor(port, pros::v5::MotorGears::blue), 
    vel_controller(vel_controller), 
    gear_ratio(output_rpm / 600){
    
}

void Motor::move(std::uint8_t speed){
    pros::Motor::move(speed);
}

void Motor::move_voltage(double voltage){
    pros::Motor::move_voltage((std::uint32_t)(1000 * voltage));
}