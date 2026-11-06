#pragma once
#include "motor.hpp"

inline function<double, double, double, double, std::uint32_t, motor_consts> get_lyapunov(double k, motor_consts motor_constants, function<double, double> J){
    return function<double, double, double, double, std::uint32_t, motor_consts>([](double velocity, double target, double position, std::uint32_t time, motor_consts motor_constants){
        return double(std::clamp(motor_constants.Ke * velocity, -12.0, 12.0));
    });
}