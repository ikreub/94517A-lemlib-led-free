#include "../include/RAMSETE/ramsete.hpp"

ramsete::ramsete(pros::MotorGroup& left_motors, 
                 pros::MotorGroup& right_motors, 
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
                 int wheels_per_side) :
                 left_motors(left_motors),
                 right_motors(right_motors),
                 zetta(zetta),
                 b(b),
                 track_width(track_width),
                 eMass(robot_mass / 2),
                 A(433101.955374 * Motors_per_side / rpm / wheel_diameter / robot_mass / 3.8),
                 B(4135819.02364 * Motors_per_side / rpm / rpm / wheel_diameter / robot_mass / 3.8),
                 velocity_controller(left_motors, 
                 right_motors, 
                 ka, 
                 kl, 
                 rpm, 
                 Motors_per_side, 
                 robot_mass, 
                 robot_width, 
                 robot_length,
                 track_width,
                 wheel_diameter,
                 average_mass_of_wheel,
                 wheels_per_side){

                 }

double ramsete::curvature(double t, path Path){
    pos der = Path.get_derivative(t);
    pos derder = Path.get_second_derivative(t);

    double sum_squares = der.x * der.x + der.y * der.y;

    return (der.x * derder.y - derder.x * der.y) / sqrt(sum_squares * sum_squares * sum_squares);
}

void ramsete::generate_path(path Path, ramsete_params params){
    std::vector<double> cp = {0};
    double S = 0;
    while (S <= 1){
        S = PNR(S, params.path_density_in * 0.0254, 4, Path);
        cp.push_back(S);
    }

    std::vector<double> vmax = {0};

    for (int i = 1; i < cp.size(); i++){
        vmax.push_back(fmin(sqrt(vmax[i - 1] * vmax[i - 1] - B * params.path_density_in * 0.0254 * vmax[i - 1] + A * params.path_density_in * 0.0254), velocity_controller.get_max_velocity() / (1 + fabs(curvature(cp[i], Path)) * track_width / 2)));
    }

    vmax.back() = 0;
    
    std::vector<double> omega(vmax.size(), 0);

    for(int i = vmax.size(); i > 0; i--){
        vmax[i - 1] = fmin(vmax[i - 1], B * params.path_density_in * 0.0254 + 2 * sqrt(B * B * params.path_density_in * 0.0254 * params.path_density_in * 0.0254 + A * params.path_density_in * 0.0254 + vmax[i] * vmax[i]));
        omega[i - 1] = curvature(cp[i - 1], Path) * vmax[i - 1];
    }

    std::vector<double> t_param(vmax.size(), 0);

    for(int i = 1; i < vmax.size(); i++){
        t_param[i] = t_param[i - 1] + 2 * params.path_density_in * 0.0254 / (vmax[i] + vmax[i - 1]);
    }

    std::vector<double> accel_a(vmax.size(), 0);
    std::vector<double> accel_l(vmax.size(), 0);

    for(int i = 0; i < vmax.size() - 1; i++){
        accel_a[i] = (omega[i + 1] - omega[i]) / t_param[i + 1];
        accel_l[i] = (vmax[i + 1] - vmax[i]) / t_param[i + 1];
    }

    std::vector<path_data> final_path;

    path_data current;
    
    for(int i = 0; i < vmax.size(); i++){

        current.x = Path.get(cp[i]).x;

        final_path.push_back();
    }
}

void ramsete::follow_path(path Path, uint32_t timeout, ramsete_params params){
    std::vector<double> cp = {};

}