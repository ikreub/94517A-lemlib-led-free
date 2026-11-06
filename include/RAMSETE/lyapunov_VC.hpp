#pragma once
#include "motor.hpp"


class Mi{
    public:
    Mi(){}
    virtual double get(double position){return 0.01;}
};

class dr4bMi : private Mi{
    private:
    double A;
    double B;
    public:
    dr4bMi(double legnth, double weight_of_single_bar, double weight_of_claw) : Mi(), A(0.00086 * weight_of_single_bar * legnth * legnth + 0.00064516 * weight_of_claw * legnth * legnth), B(0.00258064 * weight_of_single_bar * legnth * legnth + 0.00258064 * weight_of_claw * legnth * legnth){}

    double get(double position) override {
        double Cos = cos(position);
        return A + B * Cos * Cos;
    }
};

class wheelMi : private Mi{
    private:
    double inertia;
    public:
    wheelMi(double robot_mass, double robot_width, double robot_length, double robot_track_width, double wheel_size, double mass_of_wheel, int num_of_wheels) :
        inertia((robot_mass * (1 + (robot_length * robot_length + robot_width * robot_width) / 3 / robot_track_width / robot_track_width) + num_of_wheels * mass_of_wheel) / 2){}

    double get(double position) override {return inertia;}
};

class lyapunov : public VC{
    private:
    double k;
    motor_consts mcs;
    Mi J;
    public:
    lyapunov(const double k, const motor_consts motor_consts, Mi mi) : k(k), mcs(motor_consts), J(mi){}

    double set_velocity(double velocity, double target_v, double target_a, double position, std::uint32_t time) override{
        return std::clamp(mcs.Ke * velocity + (target_a - k * (velocity - target_v)) * mcs.Ra * J.get(position) / mcs.Kt, -12.0, 12.0);
    }
};