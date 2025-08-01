#include <sim_control/control_node.hpp>
#include <servo_sim/msg/servo_position.hpp>


/**
 * @brief ControlNode class for sim_control package.
 * @input topic: /yolo/detections:yolo_msgs/msg/DetectionArray
 * @output topic: /track_error:std_msgs/msg/Float64MultiArray 
    index 0 for x axis' err,1 for y axis' err
 * @input topic: /camera/image_raw:sensor_msgs/msg/Image
 * @output topic: /servo/command:servo_sim/msg/ServoPosition
 * @note uses pid to control servo position based on track error
 */


int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto control_node = std::make_shared<ControlNode>();
    rclcpp::spin(control_node);
    rclcpp::shutdown();
    return 0;
}