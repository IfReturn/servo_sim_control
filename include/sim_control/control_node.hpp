#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <servo_sim/msg/servo_position.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <yolo_msgs/msg/detection_array.hpp>
#include <sensor_msgs/msg/image.hpp>
/**
 * @brief ControlNode class for sim_control package.
 * @input topic: /yolo/detections:yolo_msgs/msg/DetectionArray
 * @output topic: /track_error:std_msgs/msg/Float64MultiArray 
    index 0 for x axis' err,1 for y axis' err
 * @input topic: /camera/image_raw:sensor_msgs/msg/Image
 * @output topic: /servo/command:servo_sim/msg/ServoPosition
 * @note uses pid to control servo position based on track error
 */
class ControlNode : public rclcpp::Node {

    public:
        ControlNode():Node("control_node") {
            // Initialize parameters
            this->declare_parameter("kp", 0.01);
            this->declare_parameter("ki", 0.0005);
            this->declare_parameter("kd", 0.0);
            this->get_parameter("kp", kp_);
            this->get_parameter("ki", ki_);
            this->get_parameter("kd", kd_);

            // Initialize variables
            prev_error_x_ = 0.0;
            prev_error_y_ = 0.0;
            integral_x_ = 0.0;
            integral_y_ = 0.0;

            // Create publisher and subscriber
            servo_pub_ = this->create_publisher<servo_sim::msg::ServoPosition>("servo/command", 10);

            image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                "camera/image_raw", 10, 
                [this](sensor_msgs::msg::Image::UniquePtr msg) {
                    // get image width and height
                    RCLCPP_INFO(this->get_logger(), "Received image with width: %d, height: %d", msg->width, msg->height);
                    image_width_ = msg->width;
                    image_height_ = msg->height;
                    // destroy self
                    image_sub_.reset();
                });

            track_error_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>("track_error", 10);

            yolo_detections_sub_ = this->create_subscription<yolo_msgs::msg::DetectionArray>(
                "yolo/detections", 10, 
                [this](yolo_msgs::msg::DetectionArray::UniquePtr msg) {
                    if(msg->detections.empty()||image_width_==0||image_height_==0) {
                        return;
                    }
                    // get first object
                    auto detection = msg->detections[0];
                    double center_x = detection.bbox.center.position.x;
                    double center_y = detection.bbox.center.position.y;
                    double error_x = (center_x - image_width_ / 2.0) / (image_width_ / 2.0);
                    double error_y = (center_y - image_height_ / 2.0) / (image_height_ / 2.0);
                    // Create and publish track error
                    std_msgs::msg::Float64MultiArray::UniquePtr track_error_msg = std::make_unique<std_msgs::msg::Float64MultiArray>();
                    track_error_msg->data.push_back(error_x);
                    track_error_msg->data.push_back(error_y);
                    track_error_pub_->publish(std::move(track_error_msg));
                });


            track_error_sub_ = this->create_subscription<std_msgs::msg::Float64MultiArray>(
                "track_error", 10, 
                [this](std_msgs::msg::Float64MultiArray::UniquePtr msg) {
                    double err_x = msg->data[0];
                    double err_y = msg->data[1];
                    
                    // PID control logic
                    double derivative_x = err_x - prev_error_x_;
                    double derivative_y = err_y - prev_error_y_;

                    integral_x_ += err_x;
                    integral_y_ += err_y;
                    // intergral erase
                    if(err_x < 0.01 && err_x > -0.01) {
                        integral_x_ = 0;
                    }
                    if(err_y < 0.01 && err_y > -0.01) {
                        integral_y_ = 0;
                    }

                    double control_x = -(kp_ * err_x + ki_ * integral_x_ + kd_ * derivative_x);
                    double control_y = -(kp_ * err_y + ki_ * integral_y_ + kd_ * derivative_y); 
                    prev_error_x_ = err_x;
                    prev_error_y_ = err_y;
                    RCLCPP_INFO(this->get_logger(), "Control values: x: %f, y: %f", control_x, control_y);
                    // Create and publish servo command
                    servo_sim::msg::ServoPosition::UniquePtr servo_command = std::make_unique<servo_sim::msg::ServoPosition>();
                    servo_command->horizontal = control_x + current_horizontal_;
                    servo_command->vertical = control_y + current_vertical_;

                    servo_pub_->publish(std::move(servo_command));
                });

                servo_position_sub_ = this->create_subscription<servo_sim::msg::ServoPosition>(
                    "servo/position", 10, 
                    [this](servo_sim::msg::ServoPosition::UniquePtr msg) {
                        current_horizontal_ = msg->horizontal;
                        current_vertical_ = msg->vertical;
                        RCLCPP_INFO(this->get_logger(), "Current servo position: horizontal: %f, vertical: %f", current_horizontal_, current_vertical_);
                    });
        }


    private:
        rclcpp::Publisher<servo_sim::msg::ServoPosition>::SharedPtr servo_pub_;
        rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr track_error_pub_;
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr track_error_sub_;
        rclcpp::Subscription<yolo_msgs::msg::DetectionArray>::SharedPtr yolo_detections_sub_;
        rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
        rclcpp::Subscription<servo_sim::msg::ServoPosition>::SharedPtr servo_position_sub_;
        double kp_, ki_, kd_;
        double prev_error_x_, prev_error_y_;
        double integral_x_, integral_y_;
        int image_width_, image_height_;
        double current_horizontal_, current_vertical_;
};