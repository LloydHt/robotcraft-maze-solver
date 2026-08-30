#include <ros/ros.h>
#include <ros/package.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <sensor_msgs/LaserScan.h>
#include <opencv2/opencv.hpp>
#include <yaml-cpp/yaml.h>
#include <tf/transform_datatypes.h>
#include <queue>
#include <vector>
#include <cmath>

class WPAMazeSolver {
private:
    ros::NodeHandle nh_;
    ros::Publisher cmd_vel_pub_;
    ros::Subscriber pose_sub_;
    ros::Subscriber laser_sub_;
    cv::Mat M_; // Grille d'occupation
    std::vector<double> x_coords_, y_coords_;
    double res_, origin_x_, origin_y_;
    double x_robot_, y_robot_, theta_robot_;
    bool pose_received_;
    sensor_msgs::LaserScan latest_scan_;
    bool scan_received_;
    double robot_radius_; // Rayon du robot en mètres

public:
    WPAMazeSolver(const std::string& yaml_file, const std::string& pgm_file) : 
        pose_received_(false), scan_received_(false), robot_radius_(0.3) {
        
        cmd_vel_pub_ = nh_.advertise<geometry_msgs::Twist>("/cmd_vel", 10);
        pose_sub_ = nh_.subscribe("/amcl_pose", 10, &WPAMazeSolver::poseCallback, this);
        laser_sub_ = nh_.subscribe("/base_scan", 10, &WPAMazeSolver::laserCallback, this);
        
        loadMap(yaml_file, pgm_file);
    }

    void laserCallback(const sensor_msgs::LaserScan::ConstPtr& msg) {
        latest_scan_ = *msg;
        scan_received_ = true;
    }

    void loadMap(const std::string& yaml_file, const std::string& pgm_file) {
        YAML::Node map_meta = YAML::LoadFile(yaml_file);
        res_ = map_meta["resolution"].as<double>();
        origin_x_ = map_meta["origin"][0].as<double>();
        origin_y_ = map_meta["origin"][1].as<double>();
        int negate = map_meta["negate"].as<int>(0);

        M_ = cv::imread(pgm_file, cv::IMREAD_GRAYSCALE);
        if (M_.empty()) {
            ROS_ERROR("Could not load PGM file: %s", pgm_file.c_str());
            throw std::runtime_error("PGM file loading failed");
        }

        int height = M_.rows;
        int width = M_.cols;

        // Calculer le nombre de cellules nécessaires pour le rayon du robot
        int robot_cells = std::ceil(robot_radius_ / res_);

        // Créer la grille d'occupation avec dilatation pour la taille du robot
        cv::Mat M_binary = cv::Mat::zeros(height, width, CV_32S);
        for (int i = 0; i < height; ++i) {
            for (int j = 0; j < width; ++j) {
                double val = M_.at<uchar>(i, j) / 255.0;
                double occ = negate ? (1.0 - val) : val;
                if (occ > 0.8) {
                    M_binary.at<int>(i, j) = 1; // Libre
                } else {
                    M_binary.at<int>(i, j) = 0; // Obstacle
                }
            }
        }

        // Dilater les obstacles pour prendre en compte la taille du robot
        cv::Mat M_dilated = M_binary.clone();
        for (int i = 0; i < height; ++i) {
            for (int j = 0; j < width; ++j) {
                if (M_binary.at<int>(i, j) == 0) { // Si c'est un obstacle
                    for (int di = -robot_cells; di <= robot_cells; ++di) {
                        for (int dj = -robot_cells; dj <= robot_cells; ++dj) {
                            int ni = i + di;
                            int nj = j + dj;
                            if (ni >= 0 && ni < height && nj >= 0 && nj < width) {
                                if (std::sqrt(di*di + dj*dj) <= robot_cells) {
                                    M_dilated.at<int>(ni, nj) = 0; // Marquer comme obstacle
                                }
                            }
                        }
                    }
                }
            }
        }

        M_ = M_dilated;

        // Calculer les coordonnées
        x_coords_.resize(width);
        y_coords_.resize(height);
        for (int j = 0; j < width; ++j) {
            x_coords_[j] = origin_x_ + j * res_ + res_ / 2.0;
        }
        for (int i = 0; i < height; ++i) {
            y_coords_[i] = origin_y_ + (height - 1 - i) * res_ + res_ / 2.0;
        }

        ROS_INFO("Map loaded: %dx%d, res=%.3f, robot_radius=%.2f", width, height, res_, robot_radius_);
    }

    std::pair<int, int> findGridPos(double x, double y) {
        int col = 0, row = 0;
        double min_x_dist = std::abs(x_coords_[0] - x);
        double min_y_dist = std::abs(y_coords_[0] - y);
        for (size_t j = 1; j < x_coords_.size(); ++j) {
            double dist = std::abs(x_coords_[j] - x);
            if (dist < min_x_dist) {
                min_x_dist = dist;
                col = j;
            }
        }
        for (size_t i = 1; i < y_coords_.size(); ++i) {
            double dist = std::abs(y_coords_[i] - y);
            if (dist < min_y_dist) {
                min_y_dist = dist;
                row = i;
            }
        }
        return {row, col};
    }

    std::vector<std::pair<int, int>> wavefrontPlanning(int start_row, int start_col, int target_row, int target_col) {
        int height = M_.rows;
        int width = M_.cols;

        std::vector<std::pair<int, int>> A = {
            {0, 1},    // droite
            {1, 0},    // bas
            {0, -1},   // gauche  
            {-1, 0},   // haut
            {1, 1},    // diagonale bas-droite
            {1, -1},   // diagonale bas-gauche
            {-1, 1},   // diagonale haut-droite
            {-1, -1}   // diagonale haut-gauche
        };
        cv::Mat C = cv::Mat::zeros(height, width, CV_32S);
        C.at<int>(target_row, target_col) = 1;

        std::queue<std::pair<int, int>> O;
        O.push({target_row, target_col});
        
        while (!O.empty()) {
            auto [curr_row, curr_col] = O.front();
            O.pop();
            for (const auto& [dr, dc] : A) {
                int nr = curr_row + dr;
                int nc = curr_col + dc;
                if (nr >= 0 && nr < height && nc >= 0 && nc < width && 
                    M_.at<int>(nr, nc) == 1 && C.at<int>(nr, nc) == 0) {
                    C.at<int>(nr, nc) = C.at<int>(curr_row, curr_col) + 1;
                    O.push({nr, nc});
                }
            }
        }

        if (C.at<int>(start_row, start_col) == 0) {
            throw std::runtime_error("No path exists from start to target");
        }

        std::vector<std::pair<int, int>> P = {{start_row, start_col}};
        while (P.back() != std::make_pair(target_row, target_col)) {
            auto [curr_row, curr_col] = P.back();
            int current_value = C.at<int>(curr_row, curr_col);
            
            std::pair<int, int> next_cell = {-1, -1};
            int min_value = current_value;
            
            for (const auto& [dr, dc] : A) {
                int nr = curr_row + dr;
                int nc = curr_col + dc;
                if (nr >= 0 && nr < height && nc >= 0 && nc < width && 
                    C.at<int>(nr, nc) > 0 && C.at<int>(nr, nc) < min_value) {
                    min_value = C.at<int>(nr, nc);
                    next_cell = {nr, nc};
                }
            }
            
            if (next_cell.first == -1) {
                throw std::runtime_error("Path construction failed");
            }
            
            P.push_back(next_cell);
        }

        return P;
    }

    void poseCallback(const geometry_msgs::PoseWithCovarianceStamped::ConstPtr& msg) {
        x_robot_ = msg->pose.pose.position.x;
        y_robot_ = msg->pose.pose.position.y;
        auto orientation = msg->pose.pose.orientation;
        double roll, pitch, yaw;
        tf::Matrix3x3(tf::Quaternion(orientation.x, orientation.y, orientation.z, orientation.w)).getRPY(roll, pitch, yaw);
        theta_robot_ = yaw;
        pose_received_ = true;
    }

    double getMinDistanceInCone(double angle_min, double angle_max) {
        if (!scan_received_) return std::numeric_limits<double>::infinity();
        
        int start_index = (angle_min - latest_scan_.angle_min) / latest_scan_.angle_increment;
        int end_index = (angle_max - latest_scan_.angle_min) / latest_scan_.angle_increment;
        
        double min_distance = std::numeric_limits<double>::infinity();
        for (int i = start_index; i <= end_index; ++i) {
            if (i >= 0 && i < latest_scan_.ranges.size()) {
                double range = latest_scan_.ranges[i];
                if (!std::isinf(range) && !std::isnan(range) && range > latest_scan_.range_min) {
                    min_distance = std::min(min_distance, range);
                }
            }
        }
        return min_distance;
    }

    void followPath(const std::vector<std::pair<double, double>>& path_world) {
        ros::Rate rate(10);
        size_t current_waypoint = 1;
        
        while (ros::ok() && pose_received_ && current_waypoint < path_world.size()) {
            const auto& [target_x, target_y] = path_world[current_waypoint];
            
            double dx = target_x - x_robot_;
            double dy = target_y - y_robot_;
            double distance = std::sqrt(dx * dx + dy * dy);
            double target_theta = std::atan2(dy, dx);
            double angle_diff = target_theta - theta_robot_;
            
            while (angle_diff > M_PI) angle_diff -= 2 * M_PI;
            while (angle_diff < -M_PI) angle_diff += 2 * M_PI;
            
            geometry_msgs::Twist cmd;

            // Détection d'obstacle simple
            double front_dist = getMinDistanceInCone(-0.3, 0.3);

            if (front_dist < 0.3) {
                // Obstacle détecté
                ROS_WARN("Obstacle à %.2fm - Évitement", front_dist);
                cmd.linear.x = 0.0;
                cmd.angular.z = -0.4;
            }
            else {
                // Navigation normale
                cmd.linear.x = 0.25;
                cmd.angular.z = angle_diff * 0.85;
            }

            if (distance < 0.2) {
                ROS_INFO("Waypoint %zu atteint", current_waypoint);
                current_waypoint++;
                continue;
            }

            cmd_vel_pub_.publish(cmd);
            rate.sleep();
            ros::spinOnce();
        }

        geometry_msgs::Twist cmd;
        cmd_vel_pub_.publish(cmd);
        ROS_INFO("Destination atteinte!");
    }

    void run(double x_start, double y_start, double x_intermediate, double y_intermediate, double x_target, double y_target) {
        while (ros::ok() && (!pose_received_ || !scan_received_)) {
            ROS_INFO("En attente des données...");
            ros::spinOnce();
            ros::Duration(0.1).sleep();
        }

        // Étape 1 : Planifier et suivre le chemin vers le point intermédiaire
        auto start_idx = findGridPos(x_start, y_start);
        auto intermediate_idx = findGridPos(x_intermediate, y_intermediate);

        ROS_INFO("Planification vers le point intermédiaire (%.3f, %.3f)", x_intermediate, y_intermediate);
        auto path_to_intermediate = wavefrontPlanning(start_idx.first, start_idx.second, 
                                                    intermediate_idx.first, intermediate_idx.second);

        std::vector<std::pair<double, double>> path_world_intermediate;
        for (const auto& [row, col] : path_to_intermediate) {
            path_world_intermediate.emplace_back(x_coords_[col], y_coords_[row]);
        }

        ROS_INFO("Chemin vers intermédiaire calculé avec %zu waypoints", path_world_intermediate.size());
        followPath(path_world_intermediate);

        // Étape 2 : Planifier et suivre le chemin vers le point final
        auto current_idx = findGridPos(x_intermediate, y_intermediate); // Utiliser la position intermédiaire comme départ
        auto goal_idx = findGridPos(x_target, y_target);

        ROS_INFO("Planification vers le point final (%.3f, %.3f)", x_target, y_target);
        auto path_to_target = wavefrontPlanning(current_idx.first, current_idx.second, 
                                               goal_idx.first, goal_idx.second);

        std::vector<std::pair<double, double>> path_world_target;
        for (const auto& [row, col] : path_to_target) {
            path_world_target.emplace_back(x_coords_[col], y_coords_[row]);
        }

        ROS_INFO("Chemin vers final calculé avec %zu waypoints", path_world_target.size());
        followPath(path_world_target);
    }
};

int main(int argc, char** argv) {
    ros::init(argc, argv, "wpa_maze_solver");
    try {
        std::string package_path = ros::package::getPath("robotcraft_maze");
        if (package_path.empty()) {
            throw std::runtime_error("Unable to find ROS package 'robotcraft_maze'. Check that the workspace is built and sourced.");
        }

        std::string yaml_file = package_path + "/maps_slam/maze.yaml";
        std::string pgm_file = package_path + "/maps_slam/maze.pgm";

        WPAMazeSolver solver(yaml_file, pgm_file);
        double x_start = -0.224, y_start = 1.822; 
        double x_intermediate = 2.326, y_intermediate = -1.807; // Point intermédiaire
        double x_target = 0.623, y_target = -2.650; // Point final (précédemment en commentaire)
        solver.run(x_start, y_start, x_intermediate, y_intermediate, x_target, y_target);
    } catch (const std::exception& e) {
        ROS_ERROR("Erreur: %s", e.what());
        return 1;
    }
    return 0;
}