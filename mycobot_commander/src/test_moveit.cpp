#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<rclcpp::Node>("test_moveit");
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  auto spinner = std::thread([&executor]() {
    executor.spin();
  });

  auto arm = moveit::planning_interface::MoveGroupInterface(node, "arm");
  arm.setMaxVelocityScalingFactor(1.0);
  arm.setMaxAccelerationScalingFactor(1.0);

//   // Named goal
//   arm.setStartStateToCurrentState();
//   arm.setNamedTarget("ready");

//   moveit::planning_interface::MoveGroupInterface::Plan plan1;
//   bool success1 = (arm.plan(plan1) == moveit::core::MoveItErrorCode::SUCCESS);

//   if (success1)
//   {
//     // Execute the plan
//     arm.execute(plan1);
//   }

//   // Joint Goal

//   std:: vector<double> joints = {1.5, 0.5, 0.0, 1.5, 0.0, -0.7};

//   arm.setStartStateToCurrentState();
//   arm.setJointValueTarget(joints);

  // Pose Goal

  tf2::Quaternion q;
  q.setRPY(0.008, 0.0, 0.0);
  q = q.normalize();

  geometry_msgs::msg::Pose target_pose;
//   target_pose.header.frame_id = "base_link";
//   target_pose.pose.position.x = 0.061;
//   target_pose.pose.position.y = 0.02;
//   target_pose.pose.position.z = 0.41;
//   target_pose.pose.orientation.x = q.getX();
//   target_pose.pose.orientation.y = q.getY();
//   target_pose.pose.orientation.z = q.getZ();
//   target_pose.pose.orientation.w = q.getW();

  target_pose = arm.getCurrentPose().pose;
  RCLCPP_INFO(node->get_logger(), "Current pose: x=%f, y=%f, z=%f", target_pose.position.x, target_pose.position.y, target_pose.position.z);
  target_pose.position.x = 0.1;
  target_pose.position.y += 0.15;
  target_pose.position.z -= 0.1;

  arm.setStartStateToCurrentState();
  arm.setPoseTarget(target_pose);

  moveit::planning_interface::MoveGroupInterface::Plan plan1;
  bool success1 = (arm.plan(plan1) == moveit::core::MoveItErrorCode::SUCCESS);

  if (success1)
  {
    // Execute the plan
    arm.execute(plan1);
  }

  rclcpp::shutdown();
  spinner.join();
  return 0;
}
