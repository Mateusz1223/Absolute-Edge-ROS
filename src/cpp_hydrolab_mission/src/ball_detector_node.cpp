#include <chrono>
#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>

#include <cpp_hydrolab_mission/libhelpers.h>


using namespace std::chrono_literals;
using std::placeholders::_1;

class BallDetectorNode : public rclcpp::Node {
public:
	BallDetectorNode() :
		Node("ball_detector")
	{
		this->declare_parameter<std::string>("world_name", "hydrolab_built");
		this->declare_parameter<std::string>("camera_model_name", "x500_gimbal_0");
		this->declare_parameter<std::string>("camera_topic", "");
		this->declare_parameter<double>("publish_interval_s", 0.1);
		this->declare_parameter<double>("min_detection_area_px", 80.0);
		this->declare_parameter<bool>("show_debug_view", false);

		world_name_ = this->get_parameter("world_name").as_string();
		camera_model_name_ = this->get_parameter("camera_model_name").as_string();
		camera_topic_ = this->get_parameter("camera_topic").as_string();
		publish_interval_s_ =
				std::max(this->get_parameter("publish_interval_s").as_double(), 0.05);
		min_detection_area_px_ =
				std::max(this->get_parameter("min_detection_area_px").as_double(), 1.0);
		show_debug_view_ = this->get_parameter("show_debug_view").as_bool();

		if (camera_topic_.empty()) {
			camera_topic_ = "/world/" + world_name_ + "/model/" + camera_model_name_ +
					"/link/camera_link/sensor/camera/image";
		}

		result_publisher_ = this->create_publisher<std_msgs::msg::String>(
				"/vision/ball_detection/result", 10);

		request_subscriber_ = this->create_subscription<std_msgs::msg::String>(
				"/vision/ball_detection/request", 10,
				std::bind(&BallDetectorNode::request_callback, this, _1));

		if (!gz_node_.Subscribe(camera_topic_, &BallDetectorNode::image_callback,
					this)) {
			RCLCPP_ERROR(this->get_logger(),
					"Failed to subscribe to Gazebo topic: %s",
					camera_topic_.c_str());
		}
	}

private:
	enum class COLOR { RED,
		GREEN,
		BLUE,
		YELLOW,
		ALL };

	COLOR string_to_color(const std::string &color)
	{
		if (color == "red") {
			return COLOR::RED;
		}
		if (color == "green") {
			return COLOR::GREEN;
		}
		if (color == "blue") {
			return COLOR::BLUE;
		}
		if (color == "yellow") {
			return COLOR::YELLOW;
		}
		if (color == "all") {
			return COLOR::ALL;
		}

		throw std::invalid_argument("Invalid color: " + color);
	}

	void request_callback(const std_msgs::msg::String::SharedPtr msg)
	{
		std::string request = msg->data;
		request = libhelpers::strip(request);
		request = libhelpers::to_lower(request);

		if (request.empty() || request == "stop" || request == "off" ||
				request == "disable" || request == "none") {
			detector_active_ = false;
			requested_color_ = COLOR::ALL;
			// TODO: self.publish_result([], active=False)
			RCLCPP_INFO(this->get_logger(), "Ball detection disabled.");
			// TODO: destroy debug windows if they exist

			return;
		}

		COLOR color = COLOR::ALL;
		try {
			color = string_to_color(request);
		}
		catch (const std::invalid_argument &ex) {
			RCLCPP_WARN(this->get_logger(), "Unsupported ball detection request: %s",
					request.c_str());
			return;
		}

		detector_active_ = true;
		requested_color_ = color;
		RCLCPP_INFO(this->get_logger(), "Ball detection enabled.");
	}

	void image_callback(const gz::msgs::Image &msg)
	{
		RCLCPP_INFO(this->get_logger(), "image_callback: got an image");
		(void)msg;
	}

	// ros parameters values
	std::string world_name_;
	std::string camera_model_name_;
	std::string camera_topic_;
	double publish_interval_s_ { 0.1 };
	double min_detection_area_px_ { 80.0 };
	bool show_debug_view_ { false };

	// gazebo image handling
	gz::transport::Node gz_node_;
	COLOR requested_color_ { COLOR::ALL };
	bool detector_active_ { false };
	int last_publish_ns_ { 0 };
	int last_log_ns_ { 0 };

	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_;
	rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_subscriber_;
};

int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<BallDetectorNode>());
	rclcpp::shutdown();
	return 0;
}
