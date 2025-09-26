/* Copyright 2024 Virtual Reality Labs DeKUT All Rights Reserved.
 *
 * Software License Agreement (BSD License)
 *
 * Author: Newton Kariuki <newtonkaris45@gmail.com>
 ============================================================================*/


#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/mesh.h>
#include <geometry_msgs/msg/pose.hpp>
#include <geometric_shapes/shape_operations.h>

#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>


void scaleMesh(shapes::Mesh* mesh, double scale_factor_x, double scale_factor_y, double scale_factor_z) {
    for (size_t i = 0; i < mesh->vertex_count; ++i) {
        mesh->vertices[3 * i] *= scale_factor_x;     // Scale X coordinate
        mesh->vertices[3 * i + 1] *= scale_factor_y; // Scale Y coordinate
        mesh->vertices[3 * i + 2] *= scale_factor_z; // Scale Z coordinate
    }
}

void addCollisionObjectsToScene(
    std::string file_path,
    std::string part_name,
    std::string header_frame_id,
    geometry_msgs::msg::Pose object_pose,
    std::vector<moveit_msgs::msg::CollisionObject>& collision_objects,
    std::vector<moveit_msgs::msg::ObjectColor>& object_colors,
    const std_msgs::msg::ColorRGBA& color,
    double scale_factor_x = 1.0,
    double scale_factor_y = 1.0,
    double scale_factor_z = 1.0)
{
    // Load the collision object mesh file
    shapes::Mesh* collision_object_mesh = shapes::createMeshFromResource(file_path);
    
    // Check if mesh is loaded successfully
    if (!collision_object_mesh) {
        RCLCPP_ERROR(rclcpp::get_logger("rclcpp"), "Failed to load mesh from %s", file_path.c_str());
        return;
    }

    // Scale the mesh
    scaleMesh(collision_object_mesh, scale_factor_x, scale_factor_y, scale_factor_z);
    shapes::ShapeMsg collision_object_msg;
    shapes::constructMsgFromShape(collision_object_mesh, collision_object_msg);
    shape_msgs::msg::Mesh collision_object_mesh_msg = boost::get<shape_msgs::msg::Mesh>(collision_object_msg);

    // Create a collision object
    moveit_msgs::msg::CollisionObject collision_object;

    collision_object.meshes.resize(1);
    collision_object.mesh_poses.resize(1);
    collision_object.id = part_name;
    collision_object.header.frame_id = header_frame_id;

    collision_object.meshes[0] = collision_object_mesh_msg;
    collision_object.mesh_poses[0] = object_pose;

    collision_object.operation = collision_object.ADD;

    collision_objects.push_back(collision_object);

    // Add color for this object
    moveit_msgs::msg::ObjectColor object_color;
    object_color.id = part_name;
    object_color.color = color;
    object_colors.push_back(object_color);

    // Clear the collision object mesh from memory
    delete collision_object_mesh;
}

void exit_sig_handler([[maybe_unused]] int signum)
{
    fprintf(stderr, "[pick_and_place_node] Ctrl+C cought, exit process...\n");
    exit(-1);
}

int main(int argc, char ** argv){
    
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions mode_options;
    mode_options.automatically_declare_parameters_from_overrides(true);
    auto node = rclcpp::Node::make_shared("collision_object_adder_node", mode_options);
    RCLCPP_INFO(node->get_logger(), "Collision Object Adder Node Started");

    // Create a planning scene interface
    moveit::planning_interface::PlanningSceneInterface psi;
    std::vector<moveit_msgs::msg::CollisionObject> collision_objects;
    std::vector<moveit_msgs::msg::ObjectColor> object_colors;

    double scale_factor = 1.0;

    // Add the gears to the scene

    // Define the file path and frame ID of the collision object mesh
    std::string distribution_st = "package://moveit_nodes_pkg/festo_stations/distribution_st.stl";
    std::string sorting_st = "package://moveit_nodes_pkg/festo_stations/sorting_st.stl";
    std::string header_frame_id = "world";

    // Define colors
    std_msgs::msg::ColorRGBA dark_gray;
    dark_gray.r = 0.1;  // Red channel
    dark_gray.g = 0.1;  // Green channel
    dark_gray.b = 0.1;  // Blue channel
    dark_gray.a = 1.0;  // Alpha (opacity)

    std_msgs::msg::ColorRGBA gray;
    gray.r = 0.5;
    gray.g = 0.5;
    gray.b = 0.5;
    gray.a = 1.0;

    // Define the pose of the collision objects
    geometry_msgs::msg::Pose distribution_st_pose;
    distribution_st_pose.position.x = 0.13;
    distribution_st_pose.position.y = -0.23;
    distribution_st_pose.position.z = 0.02;
    distribution_st_pose.orientation.x = 0.0;
    distribution_st_pose.orientation.y = 0.0;
    distribution_st_pose.orientation.z = 0.0;
    distribution_st_pose.orientation.w = 1.0;

    geometry_msgs::msg::Pose sorting_st_pose;
    sorting_st_pose.position.x = 0.14;
    sorting_st_pose.position.y = 0.12;
    sorting_st_pose.position.z = 0.02;
    sorting_st_pose.orientation.x = 0.0;
    sorting_st_pose.orientation.y = 0.0;
    sorting_st_pose.orientation.z = 0.0;
    sorting_st_pose.orientation.w = 1.0;


    // Add collision objects to the scene
    addCollisionObjectsToScene(distribution_st, "distribution_st", header_frame_id, distribution_st_pose, collision_objects, object_colors, gray);
    addCollisionObjectsToScene(sorting_st, "sorting_st", header_frame_id, sorting_st_pose, collision_objects, object_colors, gray);

    // Add the collision objects and their colors to the planning scene separately
    psi.applyCollisionObjects(collision_objects, object_colors);

    rclcpp::sleep_for(std::chrono::seconds(2));
    signal(SIGINT, exit_sig_handler);

    rclcpp::spin(node);
    rclcpp::shutdown();

    return 0;
}
