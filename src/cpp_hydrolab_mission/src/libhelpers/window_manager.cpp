#include <libhelpers/window_manager.h>

using namespace libhelpers;


OpenCVWindowManager::OpenCVWindowManager(std::string window_name) :
	window_name_(std::move(window_name)), worker_(&OpenCVWindowManager::run, this)
{
}


OpenCVWindowManager::~OpenCVWindowManager()
{
	{
		std::lock_guard<std::mutex> lock(mutex_);
		running_ = false;
	}

	condition_.notify_one();
	worker_.join();
}


void OpenCVWindowManager::display_frame(const cv::Mat &frame)
{
	cv::Mat copy = frame.clone();
	{
		std::lock_guard<std::mutex> lock(mutex_);
		pending_frame_ = std::move(copy);
		show_window_ = true;
	}

	condition_.notify_one();
}


void OpenCVWindowManager::close_window()
{
	{
		std::lock_guard<std::mutex> lock(mutex_);
		pending_frame_.release();
		show_window_ = false;
	}

	condition_.notify_one();
}


void OpenCVWindowManager::run()
{
	bool window_open = false;

	while (true) {
		cv::Mat frame;
		bool show_window;
		{
			std::unique_lock<std::mutex> lock(mutex_);
			condition_.wait_for(lock, std::chrono::milliseconds(100), [this, &window_open] {
				return !running_ || !pending_frame_.empty() || (window_open && !show_window_);
			});

			if (!running_) {
				break;
			}

			cv::swap(frame, pending_frame_);
			show_window = show_window_;
		}

		if (!frame.empty()) {
			cv::imshow(window_name_, frame);
			window_open = true;
		}
		else if (window_open && !show_window) {
			cv::destroyWindow(window_name_);
			cv::waitKey(1);
			window_open = false;
		}

		if (window_open) {
			cv::waitKey(1);
		}
	}

	if (window_open) {
		cv::destroyWindow(window_name_);
		cv::waitKey(1);
	}
}
