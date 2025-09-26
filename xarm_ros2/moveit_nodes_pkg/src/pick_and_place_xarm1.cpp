#include "moveit_nodes_pkg/experiment_node.hpp"
#include <std_msgs/msg/bool.hpp>  // For Bool message

using namespace std::chrono_literals;

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);

    std::shared_ptr<rclcpp::Node> node =
        rclcpp::Node::make_shared("pick_and_place_xarm", node_options);

    // Spinning up executor
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    auto spinner = std::thread([&executor]() { executor.spin(); });

    // Arm and gripper planning groups
    std::string ARM_GROUP = "xarm7";
    std::string GRIPPER_GROUP = "xarm_gripper";

    auto arm_node = std::make_shared<experiment::ExperimentNode>(node, ARM_GROUP);
    auto gripper_node = std::make_shared<experiment::ExperimentNode>(node, GRIPPER_GROUP);

    // Arbitrary home joint positions - TODO: confirm and update with final values
    std::vector<double> home_joint_positions = {0.0, 0.0, 0.0, 0.0, 0.0, -1.571, 0.0};

    // Gripper positions
    std::vector<double> open_gripper_positions = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    std::vector<double> close_gripper_positions = {0.84, 0.84, 0.84, 0.84, 0.84, 0.84};

    // Arbitrary pick pose - TODO: update with confirmed pick position values
    geometry_msgs::msg::Pose idler_pick_pose = [] {
        geometry_msgs::msg::Pose msg;
        msg.position.x = 0.56487;
        msg.position.y = -0.247078;
        msg.position.z = 0.183628;
        msg.orientation.x = 1.0;
        msg.orientation.y = 0.0;
        msg.orientation.z = 0.0;
        msg.orientation.w = 0.0;
        return msg;
    }();

    // Arbitrary place pose - TODO: update with confirmed place position values
    //0.234276
    geometry_msgs::msg::Pose idler_place_pose = [] {
        geometry_msgs::msg::Pose msg;
        msg.position.x = 0.56487;
        msg.position.y = 0.166365;
        msg.position.z = 0.183628;
        msg.orientation.x = 1.0;
        msg.orientation.y = 0.0;
        msg.orientation.z = 0.0;
        msg.orientation.w = 0.0;
        return msg;
    }();

    // Callback for activation signal
    auto activate_callback =
    [arm_node, gripper_node, home_joint_positions,
     idler_pick_pose, idler_place_pose,
     open_gripper_positions, close_gripper_positions](
        const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
            // Perform one pick-and-place cycle
            RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                        "Activation TRUE → Starting pick-and-place cycle");

            geometry_msgs::msg::Pose pick_pose = idler_pick_pose;
            geometry_msgs::msg::Pose place_pose = idler_place_pose;

            // Pick sequence
            arm_node->planToTargetPose(pick_pose);
            rclcpp::sleep_for(1s);  // Ensure the arm has reached the position

            // Open the gripper
            gripper_node->gripperOpenAndClose(open_gripper_positions);
            rclcpp::sleep_for(1s); // Add delay to ensure it has time to open

            pick_pose.position.z -= 0.05;  // Adjust for part height
            arm_node->planToTargetPose(pick_pose);
            rclcpp::sleep_for(1s); // Wait for adjustment

            // Close the gripper
            gripper_node->gripperOpenAndClose(close_gripper_positions);
            rclcpp::sleep_for(10s); // Ensure the gripper has time to close

            pick_pose.position.z += 0.1;  // Adjust for clearance
            arm_node->planToTargetPose(pick_pose);

            // Place sequence
            arm_node->planToTargetPose(place_pose);
            place_pose.position.z -= 0.05;  // Adjust for target height
            arm_node->planToTargetPose(place_pose);
            rclcpp::sleep_for(1s); // Wait for adjustment

            // Open the gripper to release the object
            gripper_node->gripperOpenAndClose(open_gripper_positions);
            rclcpp::sleep_for(10s); // Add delay

            place_pose.position.z += 0.1;  // Adjust for clearance
            arm_node->planToTargetPose(place_pose);

            RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                        "Pick-and-place cycle complete");
        } else {
            // Move to home position
            RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                        "Activation FALSE → Moving to home position");
            arm_node->planToJointSpaceTarget(home_joint_positions);
        }
    };
    // 

    // Subscriber to activation signal
    auto activate_sub = node->create_subscription<std_msgs::msg::Bool>(
        "/activate_robot_signal", 10, activate_callback);

    // Move to home on startup
    arm_node->planToJointSpaceTarget(home_joint_positions);
    spinner.join();
    rclcpp::shutdown();
    
    return 0;
}
