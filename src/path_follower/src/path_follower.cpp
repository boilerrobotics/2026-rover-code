#include <iostream>
#include <tuple>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/point32.hpp"
#include "geometry_msgs/msg/quaternion.hpp"
#include "geometry_msgs/msg/pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std;
using namespace geometry_msgs::msg;
using namespace nav_msgs::msg;

class PathPlannerNode : public rclcpp::Node {
 public:

  PathFollowerNode() : Node("path_follower_node") {

    this->declare_parameter("lookahead_distance", 0.5);
    lookahead_distance_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    lookahead_distance_handle_ = lookahead_distance_sub_->add_parameter_callback("lookahead_distance",
      [this](const rclcpp::Parameter& msg) {
        this->lookahead_distance_callback(msg);
      }
    );

    this->declare_parameter("linear_velocity", 1.0);
    linear_velocity_sub_ = std::make_shared<rclcpp::ParameterEventHandler>(this);
    linear_velocity_handle_ = linear_velocity_sub_->add_parameter_callback("linear_velocity",
      [this](const rclcpp::Parameter& msg) {
        this->linear_velocity_callback(msg);
      }
    );

    waypoints_sub_ = this->create_subscription<Path>(
        "next_waypoints", 10,
        [this](const Path::SharedPtr msg) {
            this->waypoints_callback(msg);
        }
    )

    position_sub_ = this->create_subscription<Point32>(
      "current_position", 10,
      [this](const Point32::SharedPtr msg) {
        this->position_callback(msg);
      }
    );

    orientation_pub_ = this->create_publisher<Path>("current_orientation", 10);
    velocity_pub_ = this->create_publisher<Twist>("rover_velocity", 10);
  }

 private:
  rclcpp::Publisher<Quaternion>::SharedPtr orientation_pub_;
  rclcpp::Publisher<Twist>::SharedPtr velocity_pub_;

  rclcpp::Subscription<Point32>::SharedPtr position_sub_;

  shared_ptr<rclcpp::ParameterEventHandler> lookahead_distance_sub_;
  shared_ptr<rclcpp::ParameterCallbackHandle> lookahead_distance_handle_;
  shared_ptr<rclcpp::ParameterEventHandler> linear_velocity_sub_;
  shared_ptr<rclcpp::ParameterCallbackHandle> linear_velocity_handle_;

  Pose pose_;

  double lookahead_distance_;
  double linear_velocity_;
  dobule omega_z_;

  void lookahead_distance_callback(const rclcpp::Parameter& p) {
    lookahead_distance_ = p.as_double();
  }

  void linear_velocity_callback(const rclcpp::Parameter& p) {
    linear_velocity_ = p.as_double();
  }

  void publish_velocity(double omega_z) {
    Twist velocity_msg;
    omega_z_ = omega_z;
    twist_msg.linear.x = linear_velocity_;
    twist_msg.angular.z = omega_z;
    velocity_pub_->publish(velocity_msg);
  }

  void publish_orientation(double theta) {
    Quaternion orientation_msg;
    orientation_msg.z = theta;
  }

  void position_callback(const Point32::SharedPtr msg) {

    // Need to travel 50 centimeters before updating velocity
    double buffer = 0.5;
    double dist = hypot(msg->x - pose_.position.x, msg->y - pose_.position.y);
    

    // Update current pose

    if (dist > buffer) {
        // Update current pose




        // Publish new velocity

        for (int i = 0; i < path.size() - 1; i++) {
            
            double x1 = path[i].x - x0;
            double y1 = path[i].y - y0;
            double x2 = path[i + 1].x - x0;
            double y2 = path[i + 1].y - y0;

            double dx = x2 - x1;
            double dy = y2 - y1;

            double dr = hypot(dx, dy);
            double D = x1 * y2 - x2 * y1;

            double discriminant = pow(ld, 2) * pow(dr, 2) - pow(D, 2);
            int sgn_m = sgn(dx) * sgn(dy);

            if (discriminant >= 0) {
                Point p1 = {
                    x0 + (D * dy - abs(dx) * sqrt(discriminant)) / pow(dr, 2),
                    y0 + (-D * dx - sgn_m * abs(dy) * sqrt(discriminant)) / pow(dr, 2)
                };
                Point p2 = {
                    x0 + (D * dy + abs(dx) * sqrt(discriminant)) / pow(dr, 2),
                    y0 + (-D * dx + sgn_m * abs(dy) * sqrt(discriminant)) / pow(dr, 2)
                };

                double min_x = min(path[i].x, path[i + 1].x);
                double min_y = min(path[i].y, path[i + 1].y);
                double max_x = max(path[i].x, path[i + 1].x);
                double max_y = max(path[i].y, path[i + 1].y);

                bool p1_valid = min_x <= p1.x && p1.x <= max_x &&
                                min_y <= p1.y && p1.y <= max_y;
                bool p2_valid = min_x <= p2.x && p2.x <= max_x &&
                                min_y <= p2.y && p2.y <= max_y;

                if (p1_valid && p2_valid) {
                    if (p1.distTo(path[i + 1]) < p2.distTo(path[i + 1])) {
                        g = p1;
                    } else {
                        g = p2;
                    }
                } else if (p1_valid) {
                    g = p1;
                } else if (p2_valid) {
                    g = p2;
                } else {
                    break;
                }
            } else {
                break;
            }

        }
    }

    pose_.position.x = msg->x;
    pose_.position.y = msg->y;

    auto [dstar_x, dstar_y] = dstar_planner_.get_start();

    // Convert from indices to meter distances
    double prev_x = dstar_x + 0.5;
    double prev_y = dstar_y + 0.5;

    double buffer = 0.15;

    if (abs(msg->x - prev_x) > 0.5 + buffer ||
        abs(msg->y - prev_y) > 0.5 + buffer) {
      
      dstar_planner_.update_start((int) msg->x, (int) msg->y);
      publish_path();
    }
  }

};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PathFollowerNode>());
  rclcpp::shutdown();
  return 0;
}