#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

#include <geometry_msgs/msg/pose.hpp>
#include <point_service/srv/point.hpp>


using std::placeholders::_1;
using std::placeholders::_2;
using PointSrv = point_service::srv::Point;
using moveit::planning_interface::MoveGroupInterface;


bool move_point_success = false; 

class MovePoint : public rclcpp::Node
{
  public:
    geometry_msgs::msg::Pose target_pose;
    moveit::planning_interface::MoveGroupInterface move_group_interface;
  

    MovePoint(rclcpp::Node::SharedPtr node) : Node("point_service_node"), move_group_interface(node, "panda_arm")
    {
      rclcpp::Service<PointSrv>::SharedPtr move_point_srv = this->create_service<PointSrv>(
        "move_to_point",
        std::bind(&MovePoint::move_to_point, this, _1, _2));     
    }

  private:
      void move_to_point(const std::shared_ptr<PointSrv::Request> request, std::shared_ptr<PointSrv::Response> response)
      {
          target_pose.position.x = request->point.position.x;
          target_pose.position.y = request->point.position.y;
          target_pose.position.z = request->point.position.z;
          target_pose.orientation.w = 1.0; // Set the orientation to a default value (no rotation)

          //RCLCPP_INFO(rclcpp::get_logger("rclcpp"), "Received request to move to point: (%.2f, %.2f, %.2f)", 
                      //target_pose.position.x, target_pose.position.y, target_pose.position.z);

          
          std::string move_group_name;  // The variable to store the name of the group
          //auto move_group_interface = MoveGroupInterface(move_group_name);
          this->get_parameter_or("move_group_name", move_group_name, std::string("panda_arm"));


          move_group_interface.setPoseTarget(target_pose);
         
          moveit::planning_interface::MoveGroupInterface::Plan plan;
          auto const success = static_cast<bool>(move_group_interface.plan(plan));
        
        

          if(success) {
            move_group_interface.execute(plan);
            response -> success = true;
          } else {
            //RCLCPP_ERROR(logger, "Planning failed!");
            response -> success = false;
          }
          
      }
        
         
};



int main(int argc, char* argv[])
{

  rclcpp::init(argc, argv); // Starts ros2 and passes in the command line arguments to it. This is required for ros2 to work properly.
  auto const node = std::make_shared<rclcpp::Node>("hello_moveit");

 
  auto moveNode = std::make_shared<MovePoint>(node); // Creates a shared pointer to the MovePoint class

  
  
  //auto logger = node -> get_logger(); // Creates a logger for the node

  
  


   

  
  rclcpp::spin(moveNode); 
  // Shutdown ROS
  rclcpp::shutdown();
  return 0;
}