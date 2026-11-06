#pragma once
#include "api.h"

struct motor_consts{
    double Kt = 3.47;
    double Ke = 3.47;
    double Ra = 3.8;
};

template<typename return_type, typename... args>
class function {
    private:
    using func_ptr = return_type (*)(args...);
    func_ptr func = nullptr;
    public:
    function(return_type (*func)(args...)) : func(func) {}
    return_type operator()(args... a) {
        return func(a...);
    }
};

class Motor : public pros::Motor {
    private:
    
    function<double, double, double, double, std::uint32_t> vel_controller;

    double gear_ratio;

    bool VC_on = false;

    std::uint32_t internal_clock;

    double current_velocity = 0;

    public:
    Motor(std::int8_t port, double output_rpm, function<double, double, double, double, std::uint32_t> vel_controller = function<double, double, double, double, std::uint32_t>(nullptr));

    void set_vel_controller(function<double, double, double, double, std::uint32_t> velocity_controller);
    
    void move(std::uint8_t speed);

    void move_voltage(double voltage);

    void enable_VC();

    void disable_VC();

    void set_target_velocity();

};