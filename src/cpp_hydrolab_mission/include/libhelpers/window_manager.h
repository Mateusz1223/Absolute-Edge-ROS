#include <mutex>

#include <condition_variable>
#include <thread>
#include <string>

#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>


namespace libhelpers {
class OpenCVWindowManager {
public:
	OpenCVWindowManager(std::string window_name);
	~OpenCVWindowManager();

	void display_frame(const cv::Mat &frame);
	void close_window();

private:
	void run();

	const std::string window_name_;
	std::mutex mutex_;
	std::condition_variable condition_;
	cv::Mat pending_frame_;
	bool running_ { true };
	bool show_window_ { false };
	std::thread worker_;
};
}
