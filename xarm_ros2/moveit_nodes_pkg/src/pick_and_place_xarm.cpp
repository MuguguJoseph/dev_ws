#include "moveit_nodes_pkg/experiment_node.hpp"
#include <std_msgs/msg/bool.hpp>
#include <atomic>
#include <mutex>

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
    std::vector<double> close_gripper_positions = {0.6, 0.6, 0.6, 0.6, 0.6, 0.6};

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
    geometry_msgs::msg::Pose idler_place_pose = [] {
        geometry_msgs::msg::Pose msg;
        msg.position.x = 0.558388;
        msg.position.y = 0.166365;
        msg.position.z = 0.183628;
        msg.orientation.x = 1.0;
        msg.orientation.y = 0.0;
        msg.orientation.z = 0.0;
        msg.orientation.w = 0.0;
        return msg;
    }();

    // Timeout management variables
    std::atomic<bool> timeout_active{false};
    std::atomic<bool> home_position_sent{false};
    std::atomic<bool> cycle_in_progress{false};
    std::atomic<bool> go_to_home_requested{false};  // Flag for home movement request
    std::mutex timeout_mutex;
    std::chrono::steady_clock::time_point last_placement_time;
    const auto HOME_TIMEOUT = 15s;  // 15 seconds timeout

    

    // Timer for monitoring timeout
    auto timeout_timer = node->create_wall_timer(
        1s,  // Check every second
        [&]() {
            std::lock_guard<std::mutex> lock(timeout_mutex);
            
            if (timeout_active && !home_position_sent && !cycle_in_progress) {
                auto elapsed = std::chrono::steady_clock::now() - last_placement_time;
                
                if (elapsed >= HOME_TIMEOUT) {
                    RCLCPP_WARN(rclcpp::get_logger("pick_and_place_xarm"),
                                "No activation signal for 15 seconds after part placement. "
                                "Requesting robot to move to HOME position...");
                    
                    // Set flag to trigger home movement in main thread
                    go_to_home_requested = true;
                    home_position_sent = true;
                    timeout_active = false;
                } 
                else {
                    auto remaining = std::chrono::duration_cast<std::chrono::seconds>(
                        HOME_TIMEOUT - elapsed).count();
                    
                    // Log countdown every 5 seconds when less than 10 seconds remain
                    if (remaining <= 10 && remaining % 5 == 0) {
                        RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                                    "Time until home position: %ld seconds", remaining);
                    }
                }
            }
        });

    // Separate timer to execute home movement in safe context
    auto home_executor_timer = node->create_wall_timer(
        500ms,  // Check twice per second
        [&]() {
            if (go_to_home_requested) {
                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                            "Executing home position movement...");
                
                try {
                    arm_node->planToJointSpaceTarget(home_joint_positions);
                    RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                                "Robot successfully moved to HOME position");
                } catch (const std::exception& e) {
                    RCLCPP_ERROR(rclcpp::get_logger("pick_and_place_xarm"),
                                 "Failed to move to home: %s", e.what());
                }
                
                go_to_home_requested = false;
            }
        });

    // Callback for activation signal
    auto activate_callback =
        [arm_node, gripper_node, home_joint_positions,
         idler_pick_pose, idler_place_pose,
         open_gripper_positions, close_gripper_positions,
         &timeout_active, &home_position_sent, &cycle_in_progress,
         &last_placement_time, &timeout_mutex](
            const std_msgs::msg::Bool::SharedPtr msg) {
            
            if (msg->data) {
                // Rising edge detected - cancel any pending timeout and start new cycle
                {
                    std::lock_guard<std::mutex> lock(timeout_mutex);
                    timeout_active = false;
                    home_position_sent = false;
                    cycle_in_progress = true;
                }
                
                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                            "Activation signal received! Starting pick-and-place cycle. Timeout canceled.");

                geometry_msgs::msg::Pose pick_pose = idler_pick_pose;
                geometry_msgs::msg::Pose place_pose = idler_place_pose;

                // Pick sequence
                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Moving to pick position...");
                arm_node->planToTargetPose(pick_pose);
                gripper_node->gripperOpenAndClose(open_gripper_positions);

                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Descending to part...");
                pick_pose.position.z += -0.04;  // TODO: adjust for part height
                arm_node->planToTargetPose(pick_pose);

                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Grasping part...");
                gripper_node->gripperOpenAndClose(close_gripper_positions);

                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Lifting part...");
                pick_pose.position.z += 0.1;  // TODO: adjust clearance
                arm_node->planToTargetPose(pick_pose);

                // Place sequence
                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Moving to place position...");
                arm_node->planToTargetPose(place_pose);
                
                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Descending to place...");
                place_pose.position.z += -0.04;  // TODO: adjust for target height
                arm_node->planToTargetPose(place_pose);

                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Releasing part...");
                gripper_node->gripperOpenAndClose(open_gripper_positions);

                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Retracting...");
                place_pose.position.z += 0.1;  // TODO: adjust clearance
                arm_node->planToTargetPose(place_pose);

                // Part placement complete - start timeout countdown
                {
                    std::lock_guard<std::mutex> lock(timeout_mutex);
                    last_placement_time = std::chrono::steady_clock::now();
                    timeout_active = true;
                    home_position_sent = false;
                    cycle_in_progress = false;
                }

                RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"),
                            "Pick-and-place cycle complete. Starting 15-second countdown to home position...");
            }
        };

    // Subscriber to activation signal
    auto activate_sub = node->create_subscription<std_msgs::msg::Bool>(
        "/activate_robot_signal", 10, activate_callback);

    // Move to home on startup
    RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Moving to home position on startup...");
    arm_node->planToJointSpaceTarget(home_joint_positions);
    RCLCPP_INFO(rclcpp::get_logger("pick_and_place_xarm"), "Robot ready. Waiting for activation signal...");
    
    spinner.join();
    rclcpp::shutdown();
    
    return 0;
}