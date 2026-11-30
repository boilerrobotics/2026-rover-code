#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
using std::placeholders::_1;

class MinimalSubscriber : public rclcpp::Node
{
  public:
    MinimalSubscriber(): Node("point_listener")
    {
      point_subscriber = this->create_subscription<std_msgs::msg::String>(
      "global_point", 10, std::bind(&MinimalSubscriber::topic_callback, this, _1));
    }

  private:
      void topic_callback(const std_msgs::msg::String & msg) const
      {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg.data.c_str());
      }
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr subscription_;
};



int main(int argc, char* argv[])
{
 

  rclcpp::init(argc, argv); // Starts ros2 and passes in the command line arguments to it. This is required for ros2 to work properly.
  rclpp::spin(std::make_shared<MinimalSubscriber>(rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))); // Spins the node and keeps it alive until it is shutdown. This is required for ros2 to work properly.
  // Creates the node that will automatically determine its type and wraps it in a smart pointer
  //auto const node = std::make_shared<rclcpp::Node>(
    //"moveit", // The node's name
    // This is a ros2 feature that sets an option to be true and the option is for the node to declare parameters from command line arguments
    //rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
  //);

  // Create a ROS logger
  auto const logger = rclcpp::get_logger("moveit");

  // Next step goes here
std::string move_group_name; // The variable to store the name of the group
node->get_parameter_or("move_group_name", move_group_name, std::string("panda_arm"));
  // Create the MoveIt MoveGroup Interface
using moveit::planning_interface::MoveGroupInterface;
auto move_group_interface = MoveGroupInterface(node, move_group_name);

// Set a target Pose
auto const target_pose = []{
  geometry_msgs::msg::Pose msg;
  msg.orientation.w = 1.5;
  msg.position.x = 0.5;
  msg.position.y = 0.2;
  msg.position.z = 0.5;
  return msg;
}();
move_group_interface.setPoseTarget(target_pose);

// Create a plan to that target pose
auto const [success, plan] = [&move_group_interface]{
  moveit::planning_interface::MoveGroupInterface::Plan msg;
  auto const ok = static_cast<bool>(move_group_interface.plan(msg));
  return std::make_pair(ok, msg);
}();

// Execute the plan
if(success) {
  move_group_interface.execute(plan);
} else {
  RCLCPP_ERROR(logger, "Planning failed!");
}

  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
}