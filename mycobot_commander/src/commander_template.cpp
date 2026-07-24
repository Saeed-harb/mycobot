// #include <rclcpp/rclcpp.hpp>
// #include <moveit/move_group_interface/move_group_interface.hpp>
// #include <example_interfaces/msg/bool.hpp>
// #include <example_interfaces/msg/float64_multi_array.hpp>
// #include <geometry_msgs/msg/pose_stamped.hpp>
// #include <mycobot_interfaces/msg/pose_command.hpp>

// using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
// using Bool = example_interfaces::msg::Bool;
// using FloatArray = example_interfaces::msg::Float64MultiArray;
// using PoseCmd = mycobot_interfaces::msg::PoseCommand;
// using PoseStamped = geometry_msgs::msg::PoseStamped;

// using namespace std::chrono_literals;

// class Commander 
// {
// public:
//   Commander(std::shared_ptr<rclcpp::Node> node)
//   {
//     node_ = node;
//     arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
//     arm_->setMaxVelocityScalingFactor(1.0);
//     arm_->setMaxAccelerationScalingFactor(1.0);
//     gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");
    
//     open_gripper_sub_ = node->create_subscription<Bool>(
//         "open_gripper", 10, std::bind(&Commander::openGripperCallback, this, std::placeholders::_1));

//     joint_cmd_sub_ = node->create_subscription<FloatArray>(
//         "joint_commands", 10, std::bind(&Commander::jointCmdCallback, this, std::placeholders::_1));

//     pose_cmd_sub_ = node->create_subscription<PoseCmd>(
//         "pose_commands", 10, std::bind(&Commander::poseCmdCallback, this, std::placeholders::_1));

//     current_pose_pub_ = node->create_publisher<PoseStamped>("current_pose", 10);

//     timer_ = node->create_wall_timer(0.5s, std::bind(&Commander::publishCurrentPose, this));
//     RCLCPP_INFO(node->get_logger(), "Commander node initialized.");
// }

//   void goToNamedTarget(const std::string &name)
//   {
//     arm_->setStartStateToCurrentState();
//     arm_->setNamedTarget(name);
//     planAndExecute(arm_);
//   }

//   void goToJointTarget(const std::vector<double> &joints)
//   {
//     arm_->setStartStateToCurrentState();
//     arm_->setJointValueTarget(joints);
//     planAndExecute(arm_);
//   }

//   void goToPoseTarget(double x, double y, double z, double roll, double pitch, double yaw, bool cartesian_path=false)
//   {
//     tf2::Quaternion q;
//     q.setRPY(roll, pitch, yaw);
//     q = q.normalize();
    
//     geometry_msgs::msg::PoseStamped target_pose;
//     target_pose.header.frame_id = "base_link";
//     target_pose.pose.position.x = x;
//     target_pose.pose.position.y = y;
//     target_pose.pose.position.z = z;
//     target_pose.pose.orientation.x = q.getX();
//     target_pose.pose.orientation.y = q.getY();
//     target_pose.pose.orientation.z = q.getZ();
//     target_pose.pose.orientation.w = q.getW();

//     arm_->setStartStateToCurrentState();

//     if (!cartesian_path) {
//         arm_->setPoseTarget(target_pose);
//         planAndExecute(arm_);
//     }
//     else {
//         std::vector<geometry_msgs::msg::Pose> waypoints;
//         waypoints.push_back(target_pose.pose);
//         moveit_msgs::msg::RobotTrajectory trajectory;

//         double fraction = arm_->computeCartesianPath(waypoints, 0.01, trajectory);

//         if (fraction == 1) {
//             arm_->execute(trajectory);
//         }
//     }
//   }

//   void openGripper() 
//   {
//     gripper_->setStartStateToCurrentState();
//     gripper_->setNamedTarget("open");
//     planAndExecute(gripper_);
//   }

//   void closeGripper() 
//   {
//     gripper_->setStartStateToCurrentState();
//     gripper_->setNamedTarget("closed");
//     planAndExecute(gripper_);
//   }

// private:

//   void planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface)
//   {
//     MoveGroupInterface::Plan plan;
//     bool success = (interface->plan(plan) == moveit::core::MoveItErrorCode::SUCCESS);

//     if (success) {
//       interface->execute(plan);
//     }
//   }

//   void openGripperCallback(const Bool &msg)
//   {
//     if (msg.data) {
//         openGripper();
//     }
//     else {
//         closeGripper();
//     }
//   }

//   void jointCmdCallback(const FloatArray &msg)
//   {
//     auto joints = msg.data;

//     if (joints.size() == 6) {
//       goToJointTarget(joints);
//     }
//   }

//   void poseCmdCallback(const PoseCmd &msg)
//   {
//     goToPoseTarget(msg.x, msg.y, msg.z, msg.roll, msg.pitch, msg.yaw, msg.cartesian_path);
//   }

//   void publishCurrentPose()
//   {
//     PoseStamped current_pose = arm_->getCurrentPose();
//     current_pose_pub_->publish(current_pose);
//   }

//   std::shared_ptr<rclcpp::Node> node_;
//   std::shared_ptr<MoveGroupInterface> arm_;
//   std::shared_ptr<MoveGroupInterface> gripper_;
  
//   rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
//   rclcpp::Subscription<FloatArray>::SharedPtr joint_cmd_sub_;
//   rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_sub_;
//   rclcpp::Publisher<PoseStamped>::SharedPtr current_pose_pub_;
//   rclcpp::TimerBase::SharedPtr timer_;
// };

// int main(int argc, char **argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<rclcpp::Node>("commander");
//   auto commander = Commander(node);
//   rclcpp::spin(node);
//   rclcpp::shutdown();
//   return 0;
// }



#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>

// Gripper support is disabled for the arm-only MoveIt configuration.
// #include <example_interfaces/msg/bool.hpp>
#include <example_interfaces/msg/float64_multi_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mycobot_interfaces/msg/pose_command.hpp>

#include <tf2/LinearMath/Quaternion.hpp>

using MoveGroupInterface =
  moveit::planning_interface::MoveGroupInterface;

// using Bool = example_interfaces::msg::Bool;
using FloatArray = example_interfaces::msg::Float64MultiArray;
using PoseCmd = mycobot_interfaces::msg::PoseCommand;
using PoseStamped = geometry_msgs::msg::PoseStamped;

using namespace std::chrono_literals;

class Commander
{
public:
  explicit Commander(const std::shared_ptr<rclcpp::Node> & node)
  : node_(node)
  {
    /*
     * MoveIt creates its state-monitor subscriptions using this node.
     * Our application callbacks are placed in separate callback groups so
     * they do not prevent MoveIt from processing joint-state updates.
     */
    command_callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

    pose_timer_callback_group_ = node_->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

    arm_ = std::make_shared<MoveGroupInterface>(node_, "arm");
    arm_->setMaxVelocityScalingFactor(1.0);
    arm_->setMaxAccelerationScalingFactor(1.0);

    // gripper_ = std::make_shared<MoveGroupInterface>(node_, "gripper");
    // gripper_->setMaxVelocityScalingFactor(1.0);
    // gripper_->setMaxAccelerationScalingFactor(1.0);

    /*
     * Keep all robot commands mutually exclusive.
     * Planning or executing two commands simultaneously would be unsafe and
     * could corrupt MoveGroupInterface state.
     */
    rclcpp::SubscriptionOptions command_options;
    command_options.callback_group = command_callback_group_;

    // open_gripper_sub_ = node_->create_subscription<Bool>(
    //   "open_gripper",
    //   10,
    //   std::bind(
    //     &Commander::openGripperCallback,
    //     this,
    //     std::placeholders::_1),
    //   command_options);

    joint_cmd_sub_ = node_->create_subscription<FloatArray>(
      "joint_commands",
      10,
      std::bind(
        &Commander::jointCmdCallback,
        this,
        std::placeholders::_1),
      command_options);

    pose_cmd_sub_ = node_->create_subscription<PoseCmd>(
      "pose_commands",
      10,
      std::bind(
        &Commander::poseCmdCallback,
        this,
        std::placeholders::_1),
      command_options);

    current_pose_pub_ =
      node_->create_publisher<PoseStamped>("current_pose", 10);

    timer_ = node_->create_wall_timer(
      500ms,
      std::bind(&Commander::publishCurrentPose, this),
      pose_timer_callback_group_);

    /*
     * Start the current-state monitor now instead of waiting for the first
     * planning or getCurrentPose() request.
     */
    arm_->startStateMonitor(2.0);
    // gripper_->startStateMonitor(2.0);

    RCLCPP_INFO(node_->get_logger(), "Commander node initialized.");
  }

  void goToNamedTarget(const std::string & name)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);

    arm_->setStartStateToCurrentState();

    if (!arm_->setNamedTarget(name)) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Unknown arm named target: %s",
        name.c_str());
      return;
    }

    planAndExecuteUnlocked(arm_, "arm");
  }

  void goToJointTarget(const std::vector<double> & joints)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);

    arm_->setStartStateToCurrentState();

    if (!arm_->setJointValueTarget(joints)) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Joint target was rejected by MoveIt");
      return;
    }

    planAndExecuteUnlocked(arm_, "arm");
  }

  void goToPoseTarget(
    double x,
    double y,
    double z,
    double roll,
    double pitch,
    double yaw,
    bool cartesian_path = false)
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);

    tf2::Quaternion quaternion;
    quaternion.setRPY(roll, pitch, yaw);
    quaternion.normalize();

    PoseStamped target_pose;
    target_pose.header.stamp = node_->now();
    target_pose.header.frame_id = "base_link";

    target_pose.pose.position.x = x;
    target_pose.pose.position.y = y;
    target_pose.pose.position.z = z;

    target_pose.pose.orientation.x = quaternion.x();
    target_pose.pose.orientation.y = quaternion.y();
    target_pose.pose.orientation.z = quaternion.z();
    target_pose.pose.orientation.w = quaternion.w();

    arm_->setStartStateToCurrentState();

    if (!cartesian_path) {
      if (!arm_->setPoseTarget(target_pose)) {
        RCLCPP_ERROR(
          node_->get_logger(),
          "Pose target was rejected by MoveIt");
        return;
      }

      planAndExecuteUnlocked(arm_, "arm");
      arm_->clearPoseTargets();
      return;
    }

    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target_pose.pose);

    moveit_msgs::msg::RobotTrajectory trajectory;

    const double fraction = arm_->computeCartesianPath(
      waypoints,
      0.01,
      trajectory);

    RCLCPP_INFO(
      node_->get_logger(),
      "Cartesian path completion: %.1f%%",
      fraction * 100.0);

    /*
     * Requiring exactly fraction == 1.0 can be unnecessarily strict because
     * it is a floating-point result. Accept a nearly complete trajectory.
     */
    if (fraction < 0.99) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Cartesian path is incomplete; execution cancelled");
      return;
    }

    const auto result = arm_->execute(trajectory);

    if (result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Failed to execute Cartesian trajectory");
    }
  }

#if 0  // Gripper support is disabled for the arm-only MoveIt configuration.
  void openGripper()
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);

    gripper_->setStartStateToCurrentState();

    if (!gripper_->setNamedTarget("open")) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Gripper named target 'open' was not found");
      return;
    }

    planAndExecuteUnlocked(gripper_, "gripper");
  }

  void closeGripper()
  {
    std::lock_guard<std::mutex> lock(moveit_mutex_);

    gripper_->setStartStateToCurrentState();

    if (!gripper_->setNamedTarget("closed")) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Gripper named target 'closed' was not found");
      return;
    }

    planAndExecuteUnlocked(gripper_, "gripper");
  }
#endif

private:
  /*
   * The caller must already hold moveit_mutex_.
   */
  void planAndExecuteUnlocked(
    const std::shared_ptr<MoveGroupInterface> & interface,
    const std::string & group_name)
  {
    MoveGroupInterface::Plan plan;

    RCLCPP_INFO(
      node_->get_logger(),
      "Planning for group '%s'",
      group_name.c_str());

    const auto planning_result = interface->plan(plan);

    if (planning_result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Planning failed for group '%s'",
        group_name.c_str());
      return;
    }

    RCLCPP_INFO(
      node_->get_logger(),
      "Executing plan for group '%s'",
      group_name.c_str());

    const auto execution_result = interface->execute(plan);

    if (execution_result != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Execution failed for group '%s'",
        group_name.c_str());
      return;
    }

    RCLCPP_INFO(
      node_->get_logger(),
      "Execution completed for group '%s'",
      group_name.c_str());
  }

#if 0  // Gripper support is disabled for the arm-only MoveIt configuration.
  void openGripperCallback(const Bool::SharedPtr msg)
  {
    if (msg->data) {
      openGripper();
    } else {
      closeGripper();
    }
  }
#endif

  void jointCmdCallback(const FloatArray::SharedPtr msg)
  {
    if (msg->data.size() != 6) {
      RCLCPP_ERROR(
        node_->get_logger(),
        "Expected 6 joint values, received %zu",
        msg->data.size());
      return;
    }

    goToJointTarget(msg->data);
  }

  void poseCmdCallback(const PoseCmd::SharedPtr msg)
  {
    goToPoseTarget(
      msg->x,
      msg->y,
      msg->z,
      msg->roll,
      msg->pitch,
      msg->yaw,
      msg->cartesian_path);
  }

  void publishCurrentPose()
  {
    /*
     * Do not read MoveGroupInterface state while another callback is changing
     * targets, planning, or executing.
     */
    std::unique_lock<std::mutex> lock(moveit_mutex_, std::try_to_lock);

    if (!lock.owns_lock()) {
      /*
       * A command is currently planning/executing. Skip this timer cycle
       * instead of delaying the command or publishing inconsistent state.
       */
      return;
    }

    const PoseStamped current_pose = arm_->getCurrentPose();

    /*
     * A zero timestamp indicates MoveIt still has no usable current state.
     */
    if (
      current_pose.header.stamp.sec == 0 &&
      current_pose.header.stamp.nanosec == 0)
    {
      RCLCPP_WARN_THROTTLE(
        node_->get_logger(),
        *node_->get_clock(),
        2000,
        "Current end-effector pose is not available yet");
      return;
    }

    current_pose_pub_->publish(current_pose);
  }

  std::shared_ptr<rclcpp::Node> node_;

  std::shared_ptr<MoveGroupInterface> arm_;
  // std::shared_ptr<MoveGroupInterface> gripper_;

  rclcpp::CallbackGroup::SharedPtr command_callback_group_;
  rclcpp::CallbackGroup::SharedPtr pose_timer_callback_group_;

  // rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
  rclcpp::Subscription<FloatArray>::SharedPtr joint_cmd_sub_;
  rclcpp::Subscription<PoseCmd>::SharedPtr pose_cmd_sub_;

  rclcpp::Publisher<PoseStamped>::SharedPtr current_pose_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::mutex moveit_mutex_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  const auto node_options =
    rclcpp::NodeOptions()
    .automatically_declare_parameters_from_overrides(true);

  auto node = std::make_shared<rclcpp::Node>(
    "commander",
    node_options);

  /*
   * Commander must stay alive for as long as the node and executor.
   */
  auto commander = std::make_shared<Commander>(node);

  /*
   * Multiple threads allow MoveIt's state-monitor callbacks to run while an
   * application callback is waiting during getCurrentPose(), plan(), or
   * execute().
   */
  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(),
    4);

  executor.add_node(node);
  executor.spin();

  executor.remove_node(node);

  commander.reset();
  node.reset();

  rclcpp::shutdown();
  return 0;
}
