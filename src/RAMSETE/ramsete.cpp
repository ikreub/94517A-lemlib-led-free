#include "../include/RAMSETE/ramsete.hpp"
#include <iostream>

double sinc(double x){
    return (x == 0) ? 1 : sin(x) / x;
}

ramsete::ramsete(pros::MotorGroup& left_motors, 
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
                 int wheels_per_side,
                 mvlib::Logger& log) :
                 logger(&log),
                 left_motors(left_motors),
                 right_motors(right_motors),
                 odometry(drivetrain),
                 zetta(zetta),
                 b(b),
                 track_width(track_width * .0254),
                 eMass(robot_mass / 2),
                 A(433101.955374 * Motors_per_side * 2 / rpm / wheel_diameter / robot_mass / 3.8),
                 B(4135819.02364 * Motors_per_side * 2 / rpm / rpm / wheel_diameter / robot_mass / 3.8),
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
                    task = new pros::Task(task_entry, this, "ramsete task");
                    enabled = false;
                 }

ramsete::~ramsete(){
    if(task != nullptr){
        task->remove();
        delete task;
    }
}

void ramsete::task_entry(void* param){
    ramsete* instance = static_cast<ramsete*>(param);

    instance->task_loop();
}

double ramsete::curvature(double t, path& Path){
    pos der = Path.get_derivative(t);
    pos derder = Path.get_second_derivative(t);

    double sum_squares = der.x * der.x + der.y * der.y;

    return (der.x * derder.y - derder.x * der.y) / sqrt(sum_squares * sum_squares * sum_squares);
}

double ramsete::get_vmax_percent(double global_max, std::vector<time_speed> dynamic_max, double t){
    for(time_speed i : dynamic_max){
        if(t >= i.path_time){
            return fmin(global_max, i.speed);
        }
    }
    return 1;
}

void ramsete::generate_path(path& Path, ramsete_params params){
    std::cout << "generating path\n";
    std::vector<double> cp = {0};
    double S = 0;
    while (S <= 1){
        S = PNR(S, params.path_density_in * 0.0254, 4, Path);
        //std::cout << "t value: " << S << ", \n";
        cp.push_back(S);
        logger->addWaypoint("Left Goal", {
            .tarX = 10,  // Target 10 x
            .tarY = 8,   // 8 y
            .tarT = 180, // And 180 degrees heading
            .timeoutMs = 15000, // Timeout after 15 seconds
            .linearTol = 0.5, // Consider reached if within 1.5 units
        });
    }

    std::vector<double> vmax = {0};

    //std::cout << "\nforward pass: \n";

    for (int i = 1; i < cp.size(); i++){
        vmax.push_back(fmin(sqrt(vmax[i - 1] * vmax[i - 1] - B * params.path_density_in * 0.0254 * vmax[i - 1] + A * params.path_density_in * 0.0254), velocity_controller.get_max_velocity() * get_vmax_percent(params.globalMaxSpeed, params.dynamic_max, cp[i]) / (1 + fabs(curvature(cp[i], Path)) * track_width / 2)));
        //std::cout << "fp #" << i << ": " << vmax.back() << "\n";
    }

    vmax.back() = fmin(vmax.back(), params.endSpeed * velocity_controller.get_max_velocity());
    
    std::vector<double> omega(vmax.size(), vmax.back() * curvature(cp.back(), Path));

    //std::cout << "\nbackward pass + angular velocity: \n";

    for(int i = vmax.size() - 1; i > 0; i--){
        vmax[i - 1] = fmin(vmax[i - 1], B * params.path_density_in * 0.0254 + 2 * sqrt(B * B * params.path_density_in * 0.0254 * params.path_density_in * 0.0254 + A * params.path_density_in * 0.0254 + vmax[i] * vmax[i]));
        omega[i - 1] = curvature(cp[i - 1], Path) * vmax[i - 1];
        //std::cout << "bp #" << i - 1 << ": " << vmax.at(i - 1) << ", av #" << i - 1 << ": " << omega.at(i - 1) << "\n";
    }

    std::vector<double> t_param(vmax.size(), 0);

    //std::cout << "time stepping: \n";

    for(int i = 1; i < vmax.size() - 1; i++){
        t_param[i] = t_param[i - 1] + 2 * params.path_density_in * 0.0254 / (vmax[i] + vmax[i - 1]);
        //std::cout << "time " << i << ": " << t_param[i] << "\n";
    }

    std::vector<double> accel_a(vmax.size(), 0);
    std::vector<double> accel_l(vmax.size(), 0);

    //std::cout << "acceleration calculations: \n";

    for(int i = 0; i < vmax.size() - 2; i++){
        accel_a[i] = (omega[i + 1] - omega[i]) / (t_param[i + 1] - t_param[i]);
        accel_l[i] = (vmax[i + 1] - vmax[i]) / (t_param[i + 1] - t_param[i]);
        //std::cout << "linear " << i << ": " << accel_l[i] << ", angular " << i << ": " << accel_a[i] << "\n";
    }

    std::vector<path_data> final_path;

    path_data current;
    
    for(int i = 0; i < vmax.size() - 1; i++){

        current.x = Path.get(cp[i]).x;
        current.y = Path.get(cp[i]).y;
        current.theta = atan2(Path.get_derivative(cp[i]).x, Path.get_derivative(cp[i]).y);
        current.linear_v = vmax[i];
        current.angular_v = omega[i];
        current.linear_a = accel_l[i];
        current.angular_a = accel_a[i];
        current.time = uint32_t(1000 * t_param[i]);

        final_path.push_back(current);
    }

    this->Path = final_path;
    Index = 0;
    //std::cout << "path length: " << this->Path.size() << "\n";
}

void ramsete::follow_path(path& Path, uint32_t timeout, ramsete_params params){
    //std::cout << "p at 0: " << Path.get(0) << ", p at 0.5" << Path.get(0.5) << ", p at 1: " << Path.get(1) << "\n\n";
    //pros::delay(500);
    generate_path(Path, params);
    enabled = true;
    rparams = params;
    this->timeout = timeout;
    Time = 0;
    error_range = .0254 * params.error_range;
}

void ramsete::task_loop(){
    while(true){
        if(enabled){
            //std::cout << Index << " desired point: (" << Path[Index].x << ", " << Path[Index].y << ")\n";
            lemlib::Pose position = odometry.getPose(true);
            path_data& CPP = Path[Index];

            double error_x = CPP.x - position.x * .0254;
            double error_y = CPP.y - position.y * .0254;

            pos fwd = {sin(position.theta), cos(position.theta)};
            pos side = {fwd.y, -fwd.x};

            double f_error_x = side.x * error_x + side.y * error_y;
            double f_error_y = fwd.x * error_x + fwd.y * error_y;
            double f_error_a = remainder(CPP.theta - position.theta + ((rparams.forwards) ? 0 : M_PI), 2 * M_PI);

            double k = 2 * zetta * sqrt(CPP.angular_v * CPP.angular_v + b * CPP.linear_v * CPP.linear_v);

            double linear_raw = CPP.linear_v * cos(f_error_a) + k * f_error_y;
            double angular_raw = CPP.angular_v + k * b * CPP.linear_v * sinc(f_error_a) * f_error_x + k * f_error_a;

            double left_velocity_raw = linear_raw + track_width * angular_raw / 2;
            double right_velocity_raw = linear_raw - track_width * angular_raw / 2;

            double max_vel = fmax(velocity_controller.get_max_velocity(), fmax(fabs(left_velocity_raw), fabs(right_velocity_raw)));

            double filtered_left = left_velocity_raw * velocity_controller.get_max_velocity() / max_vel;
            double filtered_right = right_velocity_raw * velocity_controller.get_max_velocity() / max_vel;

            double filtered_linear = (filtered_left + filtered_right) / 2;
            double filtered_angular = (filtered_left - filtered_right) / track_width;

            velocity_controller.set_acceleration(CPP.linear_a, CPP.angular_a);
            velocity_controller.set_velocities(filtered_angular, filtered_linear);
            velocity_controller.velocity_control(rparams.forwards);

            while(Time > Path[Index].time){
                if(Index == Path.size() - 1){
                    if(Time >= Path[Index].time + rparams.extraTime){
                        enabled = false;
                        std::cout << "disabled end of path\n";
                        left_motors.move(0);
                        right_motors.move(0);
                    }
                    break;
                }else{
                    if(fabs(f_error_y) < error_range) Index++;
                }
            }

            if(Time > timeout){
                enabled = false;
                std::cout << "disabled in: " << timeout << " ms\n";
            }
        }
        Time += pros::millis() - prev_pros_millis;
        prev_pros_millis = pros::millis();
        pros::delay(10);
    }
}

void ramsete::waitUntilDone(){
    while(enabled){
        pros::delay(10);
    }
    enabled = false;
}

void ramsete::waitUntilDist(double distance){
    distance = .0254 * distance;
    double density = rparams.path_density_in * .0254;

    if(distance <= density){
        waitUntilDone();
        return;
    }

    while(density * (Path.size() - Index - 1) > distance){
        pros::delay(10);
    }
}