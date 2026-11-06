#pragma once

#include "lyapunov_VC.hpp"

struct time_speed{
    double path_time;
    double speed;
};

struct pos{
    double x;
    double y;
    
    pos operator+(const pos& other) const{
        return pos(other.x + this->x, other.y + this->y);
    }

    pos operator-(const pos& other) const{
        return pos(this->x - other.x, this->y - other.y);
    }

    pos operator*(const double& scaler) const {
        return pos(this->x * scaler, this->y * scaler);
    }

    friend pos operator*(const double& scaler, const pos& other) {
        return other * scaler;
    }

    pos operator/(const double& dividend) const {
        return *this * (1 / dividend);
    }

    double operator!(){
        return sqrt(this->x * this->x + this->y * this->y);
    }
};

struct pose {
    pos pos;
    double theta;

    pose operator-(const pose& other) const{
        return pose(this->pos - other.pos, this->theta - other.theta);
    }
};

class path{
    public:
    path();
    virtual pos get(double t){return pos(0,0);}
    virtual pos get_derivative(double t){return pos(0,0);}
    virtual pos get_second_derivative(double t){return pos(0,0);}
};


inline double PNR(double start, double target_legnth, int iterations, path Path){
    double dist = 0;
    pos dif = pos(0,0);
    pos derivative;
    double current = start + 0.01;
    double dw = 0;
    for(int i = 0; i < iterations; ++i){
        derivative = Path.get_derivative(current);
        dif = Path.get(start) - Path.get(current);
        dist = !(dif);
        dw = (-dif.x * derivative.x - dif.y * derivative.y) / dist;
        current = current - (dist - target_legnth) / dw;
    }
    return current;
}

class bezier : path{
    public:
    bezier(pos A, pos B, pos C, pos D);

    pos get(double t) override {
        double a = 1 - t;
        return a * a * a * A + 3 * a * a * t * B + 3 * a * t * t * C + t * t * t * D;
    }
    pos get_derivative(double t) override{
        double a = 1 - t;
        return -3 * a * a * A + (3 * a * a - 6 * a * t) * B + (6 * a * t - 3 * t * t) * C + 3 * t * t * D;
    }
    pos get_second_derivative(double t) override{
        double a = 1 - t;
        return 6 * a * A + (18 * t - 12) * B + (6 - 18 * t) * C + 6 * t * D;
    }
    private:

    pos A;
    pos B;
    pos C;
    pos D;
};

struct ramsete_params{
    bool forwards = true;
    double globalMaxSpeed = 1;
    std::vector<time_speed> dynamic_max = {{0, 1}};
    double endSpeed = 0;
    uint32_t extraTime = 100;
    double path_density = 1;
    double error_range = 10;
};

class ramsete{
    private:

    MotorGroup& left_motors;
    MotorGroup& right_motors;

    double gear_ratio = 450;

    std::vector<pose> targets;

    void generate_path(path Path, ramsete_params params);

    public:
    ramsete(MotorGroup& left_motors, MotorGroup& right_motors, double rpm_output, double kleft, double kright);

    void init();

    void follow_path(path Path, uint32_t timeout, ramsete_params params = {});

    void waitUntilDone();

    void waitUntilDist(double distance);
};