#pragma once
#include "motor.hpp"

inline function<double, double, double, double, std::uint32_t> get_lyapunov(double k, motor_consts motor_constants, function<double, double> J){
    return function<double, double, double, double, std::uint32_t>([](double velocity, double target, double position, std::uint32_t time){
        target = target;
        position = position;
        time = time;
        return double(std::clamp(velocity, -12.0, 12.0));
    });
}