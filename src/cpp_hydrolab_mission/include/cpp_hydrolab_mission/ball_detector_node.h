#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include <gz/msgs/image.pb.h>
#include <gz/transport/Node.hh>
#include <opencv2/core/mat.hpp>
#include <opencv2/imgproc.hpp>

#include <libhelpers/window_manager.h>


using namespace std::chrono_literals;

class BallDetectorNode : public rclcpp::Node {
public:
	BallDetectorNode();
	~BallDetectorNode();

private:
	enum class COLOR {
		RED,
		GREEN,
		BLUE,
		YELLOW,
		ALL
	};
	static COLOR string_to_color(const std::string &color);
	static std::string color_to_string(const COLOR color);

	struct Detection {
		COLOR color;
		std::pair<int, int> center_px;
		std::pair<double, double> center_uv;
		double bounding_box_px[4];
		double radius_px;
		double area_px;
	};

	void request_callback(const std_msgs::msg::String::SharedPtr msg);
	void image_callback(const gz::msgs::Image &msg) noexcept;

	std::vector<Detection> detect_balls(const cv::Mat &image_hsv, COLOR req_color) noexcept;

	cv::Mat build_mask(const cv::Mat &hsv, COLOR color) const;

	std::optional<Detection> extract_largest_detection(
			const cv::Mat &mask, COLOR color, int width, int height) const;

	void publish_result(const std::vector<Detection> &detections,
			COLOR req_color, bool active) noexcept;

	static cv::Scalar debug_color(COLOR color) noexcept;
	void show_debug_frame(
			const cv::Mat &image_bgr,
			const std::vector<Detection> &detections,
			COLOR requested_color) const;

	// ros parameters values
	std::string world_name_;
	std::string camera_model_name_;
	std::string camera_topic_;
	std::chrono::steady_clock::duration publish_interval_ { std::chrono::milliseconds(100) };
	double min_detection_area_px_ { 80.0 };
	bool show_debug_view_ { false };

	std::unique_ptr<libhelpers::OpenCVWindowManager> window_manager_;

	// gazebo image handling
	gz::transport::Node gz_node_;
	mutable std::mutex processing_lock_;
	COLOR requested_color_ { COLOR::ALL };
	bool detector_active_ { false };
	std::chrono::steady_clock::time_point last_publish_time_ { std::chrono::steady_clock::now() };
	std::chrono::steady_clock::time_point last_log_time_ { std::chrono::steady_clock::now() };

	rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_publisher_;
	rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_subscriber_;
};
