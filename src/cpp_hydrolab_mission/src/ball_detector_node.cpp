#include <cpp_hydrolab_mission/ball_detector_node.h>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>

#include <libhelpers/helpers.h>


using std::placeholders::_1;


namespace {

constexpr double kPi = 3.14159265358979323846;

double round_to_decimals(double value, int decimals) noexcept
{
	const double scale = std::pow(10.0, decimals);
	return std::round(value * scale) / scale;
}

}  // namespace


BallDetectorNode::BallDetectorNode() :
	Node("ball_detector")
{
	RCLCPP_INFO(this->get_logger(), "I'm C++ node!");

	this->declare_parameter<std::string>("world_name", "hydrolab_built");
	this->declare_parameter<std::string>("camera_model_name", "x500_gimbal_0");
	this->declare_parameter<std::string>("camera_topic", "");
	this->declare_parameter<double>("publish_interval_s", 0.1);
	this->declare_parameter<double>("min_detection_area_px", 80.0);
	this->declare_parameter<bool>("show_debug_view", false);

	world_name_ = this->get_parameter("world_name").as_string();
	camera_model_name_ = this->get_parameter("camera_model_name").as_string();
	camera_topic_ = this->get_parameter("camera_topic").as_string();

	double publish_interval_s =
			std::max(this->get_parameter("publish_interval_s").as_double(), 0.05);
	if (!std::isfinite(publish_interval_s)) {
		publish_interval_s = 0.05;
	}
	publish_interval_ =
			std::chrono::duration_cast<std::chrono::steady_clock::duration>(
					std::chrono::duration<double>(publish_interval_s));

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

BallDetectorNode::~BallDetectorNode()
{
	if (show_debug_view_) {
		cv::destroyAllWindows();
		cv::waitKey(1);
	}
}

BallDetectorNode::COLOR BallDetectorNode::string_to_color(const std::string &color)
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

	throw std::invalid_argument("Invalid color string");
}


std::string BallDetectorNode::color_to_string(const COLOR color)
{
	switch (color) {
		case COLOR::RED: return "red";
		case COLOR::GREEN: return "green";
		case COLOR::BLUE: return "blue";
		case COLOR::YELLOW: return "yellow";
		case COLOR::ALL: return "all";
		default: return "unknown";
	}
}


void BallDetectorNode::request_callback(const std_msgs::msg::String::SharedPtr msg)
{
	std::string request = msg->data;
	request = libhelpers::strip(request);
	request = libhelpers::to_lower(request);

	std::lock_guard<std::mutex> lock(processing_lock_);

	if (request.empty() || request == "stop" || request == "off" ||
			request == "disable" || request == "none") {
		detector_active_ = false;
		requested_color_ = COLOR::ALL;
		std::vector<Detection> detections = {};
		publish_result(detections, requested_color_, false);
		RCLCPP_INFO(this->get_logger(), "Ball detection disabled.");

		if (show_debug_view_) {
			cv::destroyAllWindows();
			cv::waitKey(1);
		}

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


void BallDetectorNode::image_callback(const gz::msgs::Image &msg) noexcept
{
	BallDetectorNode::COLOR req_color;

	std::unique_lock<std::mutex> lock(processing_lock_);
	{
		if (!detector_active_) {
			return;
		}
		req_color = requested_color_;
	}
	lock.unlock();

	size_t expected_size = msg.width() * msg.height() * 3;

	if (msg.data().size() != expected_size) {
		RCLCPP_WARN(this->get_logger(), "Unexpected image payload size from Gazebo camera.");
		return;
	}

	cv::Mat image_rgb(
			static_cast<int>(msg.height()),
			static_cast<int>(msg.width()),
			CV_8UC3,
			/* Stinky but image_rgb will not be used in a way that modifies its buffer*/
			const_cast<uint8_t *>(reinterpret_cast<const uint8_t *>(msg.data().data())));

	cv::Mat image_bgr;
	cv::cvtColor(image_rgb, image_bgr, cv::COLOR_RGB2BGR);

	const auto detections = detect_balls(image_bgr, req_color);

	const auto now = std::chrono::steady_clock::now();

	if (show_debug_view_) {
		show_debug_frame(image_bgr, detections, req_color);
	}

	if (now - last_publish_time_ >= publish_interval_) {
		publish_result(detections, req_color, true);
		last_publish_time_ = now;
	}

	if (!detections.empty() && now - last_log_time_ >= std::chrono::seconds(1)) {
		std::ostringstream summary;
		bool first = true;
		for (auto det : detections) {
			if (!first) {
				summary << ", ";
			}
			first = false;

			summary << color_to_string(det.color)
					<< "@(" << det.center_px.first << "," << det.center_px.second << ")";
		}

		const std::string summary_str = summary.str();
		RCLCPP_INFO(this->get_logger(), "Ball detections: %s", summary_str.c_str());
		last_log_time_ = now;
	}
}

std::vector<BallDetectorNode::Detection> BallDetectorNode::detect_balls(
		const cv::Mat &image_bgr, COLOR req_color) noexcept
{
	std::vector<COLOR> colors_to_process = {};
	if (req_color == COLOR::ALL) {
		colors_to_process =
				std::vector<COLOR>({ COLOR::RED, COLOR::GREEN, COLOR::GREEN, COLOR::YELLOW });
	}
	else {
		colors_to_process.push_back(req_color);
	}

	std::vector<Detection> detections = {};

	cv::Mat image_hsv;
	cv::cvtColor(image_bgr, image_hsv, cv::COLOR_BGR2HSV);

	for (auto color : colors_to_process) {
		auto mask = build_mask(image_hsv, color);
		const auto det = extract_largest_detection(
				mask, color, image_bgr.cols, image_bgr.rows);

		if (det) {
			detections.push_back(*det);
		}
	}

	return detections;
}


cv::Mat BallDetectorNode::build_mask(const cv::Mat &hsv, COLOR color) const
{
	cv::Mat mask;

	switch (color) {
		case COLOR::RED: {
			// Broadened Saturation and Value to catch darker/paler red in shadows
			cv::Mat mask_1;
			cv::Mat mask_2;
			cv::inRange(hsv, cv::Scalar(0, 70, 30), cv::Scalar(10, 255, 255), mask_1);
			cv::inRange(hsv, cv::Scalar(170, 70, 30), cv::Scalar(180, 255, 255), mask_2);
			mask = mask_1 | mask_2;
			break;
		}
		case COLOR::BLUE: {
			// Broadened Saturation and Value to catch darker blue
			cv::inRange(hsv, cv::Scalar(90, 70, 30), cv::Scalar(135, 255, 255), mask);
			break;
		}
		case COLOR::GREEN: {
			// Pool / turf green; hue above yellow band to reduce cross-talk
			cv::inRange(hsv, cv::Scalar(42, 70, 30), cv::Scalar(88, 255, 255), mask);
			break;
		}
		case COLOR::YELLOW: {
			cv::inRange(hsv, cv::Scalar(18, 70, 40), cv::Scalar(38, 255, 255), mask);
			break;
		}
		case COLOR::ALL:
		default: {
			mask = cv::Mat::zeros(hsv.rows, hsv.cols, CV_8UC1);
			break;
		}
	}

	// Use a smaller kernel for OPEN to not erase small/distant balls
	const cv::Mat kernel_open =
			cv::getStructuringElement(cv::MORPH_RECT, cv::Size(2, 2));
	// Use a larger kernel for CLOSE to fill in gaps inside the ball mask
	const cv::Mat kernel_close =
			cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));

	cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel_open);
	cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel_close);

	return mask;
}


std::optional<BallDetectorNode::Detection> BallDetectorNode::extract_largest_detection(
		const cv::Mat &mask, COLOR color, int width, int height) const
{
	if (mask.empty() || width <= 0 || height <= 0) {
		return std::nullopt;
	}

	std::vector<std::vector<cv::Point>> contours;
	cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
	if (contours.empty()) {
		return std::nullopt;
	}

	// Filter contours by shape and area to avoid finding the "sky" or reflections
	std::vector<std::vector<cv::Point>> valid_contours;
	valid_contours.reserve(contours.size());

	const double max_area = static_cast<double>(width) * static_cast<double>(height) * 0.4;

	for (const auto &cnt : contours) {
		if (cnt.empty()) {
			continue;
		}

		const double area = cv::contourArea(cnt);
		if (area < min_detection_area_px_ || area > max_area) {
			continue;
		}

		const cv::Rect bbox = cv::boundingRect(cnt);
		const double aspect_ratio =
				static_cast<double>(bbox.width) / std::max(static_cast<double>(bbox.height), 1.0);

		// A tennis ball should be roughly square in its bounding box
		if (aspect_ratio < 0.3 || aspect_ratio > 3.0) {
			continue;
		}

		// Check circularity: contour area compared to its bounding circle area
		cv::Point2f center_pt;
		float radius_f = 0.0F;
		cv::minEnclosingCircle(cnt, center_pt, radius_f);

		const double radius = static_cast<double>(radius_f);
		const double circle_area = kPi * radius * radius;
		if (circle_area <= 0.0) {
			continue;
		}

		const double fill_ratio = area / circle_area;
		// A perfect circle has fill ratio of ~1.0; squares are less, weird blobs even less.
		if (fill_ratio < 0.4) {
			continue;
		}

		valid_contours.push_back(cnt);
	}

	if (valid_contours.empty()) {
		return std::nullopt;
	}

	// Take the largest valid circular contour
	const auto largest_it = std::max_element(
			valid_contours.begin(), valid_contours.end(),
			[](const auto &a, const auto &b) {
				return cv::contourArea(a) < cv::contourArea(b);
			});

	const auto &largest = *largest_it;
	const double area = cv::contourArea(largest);

	cv::Point2f enclosing_center;
	float enclosing_radius_f = 0.0F;
	cv::minEnclosingCircle(largest, enclosing_center, enclosing_radius_f);

	const cv::Moments moments = cv::moments(largest);
	if (moments.m00 == 0.0) {
		return std::nullopt;
	}

	const int centroid_x = static_cast<int>(moments.m10 / moments.m00);
	const int centroid_y = static_cast<int>(moments.m01 / moments.m00);
	const cv::Rect bb = cv::boundingRect(largest);

	Detection det;
	det.color = color;
	det.center_px = { centroid_x, centroid_y };
	det.center_uv = {
		round_to_decimals(static_cast<double>(enclosing_center.x) / static_cast<double>(width), 4),
		round_to_decimals(static_cast<double>(enclosing_center.y) / static_cast<double>(height), 4),
	};
	det.bounding_box_px[0] = static_cast<double>(bb.x);
	det.bounding_box_px[1] = static_cast<double>(bb.y);
	det.bounding_box_px[2] = static_cast<double>(bb.width);
	det.bounding_box_px[3] = static_cast<double>(bb.height);
	det.radius_px = round_to_decimals(static_cast<double>(enclosing_radius_f), 2);
	det.area_px = round_to_decimals(area, 2);

	return det;
}


void BallDetectorNode::publish_result(
		const std::vector<Detection> &detections, COLOR req_color, bool active) noexcept
{
	std::ostringstream oss;
	oss << "{\"active\": " << (active ? "true" : "false")
		<< ", \"request\": \"" << (active ? color_to_string(req_color) : "none") << "\""
		<< ", \"detections\": [";

	for (std::size_t i = 0; i < detections.size(); ++i) {
		const auto &det = detections[i];
		if (i > 0) {
			oss << ", ";
		}

		oss << "{\"color\": \"" << color_to_string(det.color) << "\""
			<< ", \"center_px\": [" << det.center_px.first << ", " << det.center_px.second << "]"
			<< ", \"center_uv\": ["
			<< std::setprecision(6) << det.center_uv.first << ", " << det.center_uv.second << "]"
			<< ", \"bounding_box_px\": ["
			<< det.bounding_box_px[0] << ", "
			<< det.bounding_box_px[1] << ", "
			<< det.bounding_box_px[2] << ", "
			<< det.bounding_box_px[3] << "]"
			<< ", \"radius_px\": " << det.radius_px
			<< ", \"area_px\": " << det.area_px
			<< "}";
	}

	oss << "]}";

	std_msgs::msg::String msg;
	msg.data = oss.str();
	result_publisher_->publish(msg);
}


cv::Scalar BallDetectorNode::debug_color(COLOR color) noexcept
{
	switch (color) {
		case COLOR::RED:
			return cv::Scalar(0, 0, 255);
		case COLOR::GREEN:
			return cv::Scalar(0, 255, 0);
		case COLOR::BLUE:
			return cv::Scalar(255, 0, 0);
		case COLOR::YELLOW:
			return cv::Scalar(0, 255, 255);
		case COLOR::ALL:
		default:
			return cv::Scalar(255, 255, 255);
	}
}


void BallDetectorNode::show_debug_frame(
		const cv::Mat &image_bgr,
		const std::vector<Detection> &detections,
		COLOR requested_color) const
{
	if (image_bgr.empty()) {
		return;
	}

	cv::Mat debug_frame = image_bgr.clone();

	for (const auto &det : detections) {
		const cv::Point center(det.center_px.first, det.center_px.second);
		const int radius_px = static_cast<int>(std::lround(det.radius_px));
		const cv::Scalar color_bgr = debug_color(det.color);
		const std::string label = color_to_string(det.color);

		cv::circle(debug_frame, center, radius_px, color_bgr, 2);
		cv::putText(
				debug_frame,
				label,
				cv::Point(center.x + 10, center.y),
				cv::FONT_HERSHEY_SIMPLEX,
				0.6,
				color_bgr,
				2,
				cv::LINE_AA);
	}

	const std::string request_text = "Request: " + color_to_string(requested_color);
	cv::putText(
			debug_frame,
			request_text,
			cv::Point(20, 30),
			cv::FONT_HERSHEY_SIMPLEX,
			0.8,
			cv::Scalar(255, 255, 255),
			2,
			cv::LINE_AA);

	cv::imshow("Ball Detector", debug_frame);
	cv::waitKey(1);
}


int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<BallDetectorNode>());
	rclcpp::shutdown();
	return 0;
}
