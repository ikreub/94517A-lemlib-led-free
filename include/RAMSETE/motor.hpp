#pragma once
#include "api.h"

struct motor_consts{
    double Kt = 3.47;
    double Ke = 3.47;
    double Ra = 3.8;
};

class VC {
    public:
    VC();

    virtual double set_velocity(double velocity, double target_v, double target_a, double position, std::uint32_t time){return 0;}

};

class Motor : public pros::Motor {
    private:
    
    VC vel_controller;

    double gear_ratio;

    bool VC_on = false;

    std::uint32_t internal_clock;

    double current_velocity = 0;

    motor_consts motor_constants;

    public:
    Motor(std::int8_t port, double output_rpm, motor_consts motor_constants, VC vel_controller = VC());

    void set_vel_controller(VC velocity_controller);
    
    void move(std::uint8_t speed);

    void move_voltage(double voltage);

    void enable_VC();

    void disable_VC();

    void set_target_velocity();

    motor_consts get_motor_consts(){return motor_constants;}

};

class MotorGroup : public pros::MotorGroup {
    private:
    VC vel_con;

    double gear_ratio;

    bool VC_on = false;

    std::uint32_t internal_clock;

    double current_velocity = 0;

    motor_consts motor_constants;

    public:
    MotorGroup(std::vector<std::int8_t> ports, double output_rpm, VC velcontroller = VC());
    
    void set_vel_controller(VC velocity_controller);

    void move(std::uint8_t speed);

    void move_voltage(double voltage);

    void enable_VC();

    void disable_VC();

    void set_target_velocity();
    
    motor_consts get_motor_consts(){return motor_constants;}
};