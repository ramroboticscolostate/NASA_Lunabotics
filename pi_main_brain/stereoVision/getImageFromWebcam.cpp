#include <opencv2/opencv.hpp>
#include <iostream>

cv::Mat getImageFromWebcam(int webcamIndex){
	cv::VideoCapture cap(webcamIndex);

	if (!cap.isOpened()) {
		std::cerr << "Error: Could not open the webcam." << std::endl;
		return -1;
	}

	cv::Mat frame;

	// converting frame to image

	return 0;
}
