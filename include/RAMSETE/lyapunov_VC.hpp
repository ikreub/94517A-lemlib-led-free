#pragma once
#include "motor.hpp"
#include <numeric>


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

class lydt{
    private:

    double ka;
    double kl;

    double Ka;
    double Kl;
    double Ke;

    double wheel_radius;
    double track_width;

    double Tva = 0;
    double Tvl = 0;

    double Taa = 0;
    double Tal = 0;

    double max_linear;
    double max_angular;

    pros::MotorGroup& left_motors;
    pros::MotorGroup& right_motors;

    public:
    lydt(pros::MotorGroup& left_motors, 
         pros::MotorGroup& right_motors, 
         double ka, 
         double kl, 
         double rpm, 
         double Motors_per_side, 
         double robot_mass, 
         double robot_width, 
         double robot_length,
         double track_width,
         double wheel_diameter,
         double average_mass_of_wheel,
         int wheels_per_side) : 
         left_motors(left_motors), 
         right_motors(right_motors), 
         ka(ka), 
         kl(kl), 
         wheel_radius(wheel_diameter * 0.0254 / 2),
         track_width(track_width * 0.0254){
        
        Ke = 360 / rpm / M_PI;
        double Kt = Motors_per_side * Ke;
        double Ra = 3.8;

        max_linear = M_PI * wheel_radius * rpm / 30;
        max_angular = 2 * max_linear / this->track_width;

        double width = .0254 * robot_width;
        double length = .0254 * robot_length;

        double RMI = robot_mass * (width * width + length * length) / 12;

        double wm = wheels_per_side * average_mass_of_wheel;
        double WMI = wm * wheel_radius * wheel_radius;

        Kl = Ra * (wheel_radius * wheel_radius * robot_mass + 2 * WMI) / 2 / Kt / wheel_radius;
        Ka = Ra * (2 * wheel_radius * wheel_radius * RMI + this->track_width * this->track_width * WMI) / 2 / Kt / this->track_width / wheel_radius;
    }

    void set_velocities(double angular, double linear){
        Tva = std::clamp(angular, -max_angular, max_angular);
        Tvl = std::clamp(linear, -max_linear, max_linear);
    }

    void set_acceleration(double linear, double angular){
        Taa = angular;
        Tal = linear;
    }

    double get_max_velocity(){
        return max_linear;
    }

    void velocity_control(){
        double v_left = std::accumulate(left_motors.get_actual_velocity_all().begin(), left_motors.get_actual_velocity_all().end(), 0) / double(left_motors.size());
        double v_right = std::accumulate(right_motors.get_actual_velocity_all().begin(), right_motors.get_actual_velocity_all().end(), 0) / double(right_motors.size());

        v_left = v_left * M_PI / 30;
        v_right = v_right * M_PI / 30;

        double Pa = -ka * wheel_radius * (v_left - v_right) / track_width + ka * Tva + Taa;
        double Pl = -kl * wheel_radius * (v_left + v_right) / 2 + kl * Tvl + Tal;

        double Vl = Kl * Pl + Ka * Pa + Ke * v_left;
        double Vr = Kl * Pl - Ka * Pa + Ke * v_left;

        double max = std::max(fabs(Vl), fabs(Vr));

        Vl = 12000 * Vl / max;
        Vr = 12000 * Vr / max;

        left_motors.move_voltage(Vl);
        right_motors.move_voltage(Vr);
    }
};