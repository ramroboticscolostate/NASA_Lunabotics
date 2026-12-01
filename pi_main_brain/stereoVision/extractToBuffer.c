#include <opencv2/opencv.hpp>
#include <cstring>

// Returns the number of bytes written, or 0 if the image is empty or the buffer is too small
size_t extractToBuffer(const cv::Mat& img, unsigned char* outBuffer, size_t bufferCapacity) {
	if (img.empty() || outBuffer == nullptr) {
		return 0;
	}

	size_t totalBytes = img.total() * img.elemSize();

	// Prevent buffer overflow if the caller didn't allocate enough space
	if (bufferCapacity < totalBytes) {
		return 0; 
	}

	if (img.isContinuous()) {
		std::memcpy(outBuffer, img.data, totalBytes);
	} else {
		size_t rowBytes = img.cols * img.elemSize();
		for (int r = 0; r < img.rows; ++r) {
			std::memcpy(outBuffer + r * rowBytes, img.ptr(r), rowBytes);
		}
	}

	return totalBytes;
}

