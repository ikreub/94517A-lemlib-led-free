#pragma once

#include "lemlib/chassis/chassis.hpp"
#include "lyapunov_VC.hpp"
#include "mvlib/api.hpp"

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

inline std::ostream& operator<<(std::ostream& os, const pos& p){
    os << "(" << p.x << ", " << p.y << ")";
    return os;
}

struct pose {
    pos posit;
    double theta;

    pose operator-(const pose& other) const{
        return pose(this->posit - other.posit, this->theta - other.theta);
    }
};

class path{
    public:
    path(){}
    virtual pos get(double t){return pos(0,0);}
    virtual pos get_derivative(double t){return pos(0,0);}
    virtual pos get_second_derivative(double t){return pos(0,0);}
};

struct path_data{
    double x;
    double y;
    double theta;
    double linear_v;
    double angular_v;
    double linear_a;
    double angular_a;
    uint32_t time;
};

inline double PNR(double start, double target_length, int max_iterations, path& Path) {
    const pos start_pos = Path.get(start);
    const double tolerance = 1e-6;
    double current = start + 0.01;

    for (int i = 0; i < max_iterations; ++i) {
        pos dif = start_pos - Path.get(current);
        double dist = !(dif); // Assumes operator! returns Euclidean norm
        double error = dist - target_length;

        // 1. Early exit if we are close enough
        if (std::abs(error) < tolerance) {
            break;
        }

        // 2. Guard against zero distance (current == start)
        if (dist < 1e-9) {
            current += 0.01;
            continue;
        }

        pos derivative = Path.get_derivative(current);
        double dw = (-dif.x * derivative.x - dif.y * derivative.y) / dist;

        // 3. Guard against perpendicular tangent (zero derivative)
        if (std::abs(dw) < 1e-9) {
            break; 
        }

        current -= error / dw;
    }

    return current;
}

class bezier : public path{
    public:
    bezier(pos A, pos B, pos C, pos D) : A(A * .0254), B(B * .0254), C(C * .0254), D(D * .0254){}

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
    double path_density_in = 1;
    double error_range = 10;
};

inline std::ostream& operator<<(std::ostream& os, const std::vector<path_data>& path){
    
    if(path.size() == 0){
        return os;
    }else{
        const path_data* C = nullptr;
        for(size_t i = 0; i < path.size(); ++i){
            C = &path.at(i);    
            os << C->time << "\t" << C->angular_a << "\t" << C->angular_v << "\t" << C->linear_a << "\t" << C->linear_v << "\t" << C->theta << "\t" << C->x << "\t" << C->y << "\n";
        }
        return os;
    }
}

class ramsete{
    private:

    ramsete_params rparams;

    lemlib::Chassis& odometry;

    pros::Task* task;

    double eMass;

    double A;

    double B;

    double b;
    double zetta;

    double track_width;

    bool enabled = false;

    lydt velocity_controller;

    pros::MotorGroup& left_motors;
    pros::MotorGroup& right_motors;

    double gear_ratio = 450;

    std::vector<path_data> Path;

    std::size_t Index = 0;

    std::uint32_t timeout = 1000;

    std::uint32_t prev_pros_millis = 0;

    std::uint32_t Time = 0;

    bool forwards = true;

    double error_range = .254;

    void generate_path(path& Path, ramsete_params params);

    static void task_entry(void* param);

    void task_loop();

    double curvature(double t, path& Path);

    double get_vmax_percent(double global_max, std::vector<time_speed> dynamix_max, double t);

    public:
    ramsete(pros::MotorGroup& left_motors, 
            pros::MotorGroup& right_motors, 
            lemlib::Chassis& drivetrain,
            double b,
            double zetta,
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
            int wheels_per_side);

    ~ramsete();

    void follow_path(path& Path, uint32_t timeout, ramsete_params params = {});

    void waitUntilDone();

    void waitUntilDist(double distance);

    int get_index(){
        return Index;
    }

    int get_max_index(){
        return Path.size() - 1;
    }

    path_data get_data(int index){
        return Path[index];
    }

    void disable(){
        enabled = false;
    }
};