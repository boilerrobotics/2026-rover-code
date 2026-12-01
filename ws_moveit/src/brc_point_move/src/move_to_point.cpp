#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

#include <geometry_msgs/msg/pose.hpp>
#include <point_service/srv/point.hpp>

using std::placeholders::_1;
using std::placeholders::_2;
using PointSrv = point_service::srv::Point;
using moveit::planning_interface::MoveGroupInterface;


bool move_point_success =false; 

class MovePoint : public rclcpp::Node
{
  public:
    MovePoint(): Node("point_service_node")
    {
      const std::shared_ptr<PointSrv::Request> request; 
      const std::shared_ptr<PointSrv::Response> response;
      service_ = this->create_service<PointSrv>(
        "move_to_point",
        std::bind(&MovePoint::handle_request, this, _1, _2));
      std::string move_group_name;  // The variable to store the name of the group
      auto move_group_interface = MoveGroupInterface(node, move_group_name);
      node->get_parameter_or("move_group_name", move_group_name, std::string("panda_arm"));
    }

  private:
      void move_to_point()
      {
          geometry_msgs::msg::Pose target_pose;
          target_pose.position.x = request -> point.x;
          target_pose.position.y = request -> point.y;
          target_pose.position.z = request -> point.z;
          target_pose.orientation.w = request -> 1.0; // Set the orientation to a default value (no rotation)
          move_group_interface.setPoseTarget(target_pose);

          auto const [success, plan] = [&move_group_interface]{
            moveit::planning_interface::MoveGroupInterface::Plan msg;
            auto const ok = static_cast<bool>(move_group_interface.plan(msg));
            return std::make_pair(ok, msg);
          }();

          if(success) {
            move_group_interface.execute(plan);
            response -> success = true
          } else {
            RCLCPP_ERROR(logger, "Planning failed!");
            response -> success = false;
          }

      }
};



int main(int argc, char* argv[])
{
 

  rclcpp::init(argc, argv); // Starts ros2 and passes in the command line arguments to it. This is required for ros2 to work properly.
  auto node = std::make_shared<MakePoint>(); // Creates a shared pointer to the MovePoint class

  rclcpp::spin(std::make_shared<MovePoint>(rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))); // Spins the node and keeps it alive until it is shutdown. This is required for ros2 to work properly.
  
 
  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
}