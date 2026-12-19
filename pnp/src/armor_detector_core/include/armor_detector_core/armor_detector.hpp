#pragma once
#include <opencv2/opencv.hpp>
#include <vector>

// PnP 解算结果
struct PoseResult {
    cv::Vec3d rvec; // 旋转向量
    cv::Vec3d tvec; // 平移向量 (tvec[2] 就是距离，单位米)
    double reproj_error; // 重投影误差（像素）
    bool valid = false;
};

class ArmorDetector {
public:
    ArmorDetector();
    cv::Mat detect(const cv::Mat& src);

    // 新增：PnP 解算接口
    // 输入：二维图像坐标的4个点，相机内参矩阵，畸变系数
    PoseResult solvePose(const std::vector<cv::Point2f>& corners_2d,
                         const cv::Mat& camera_matrix,
                         const cv::Mat& dist_coeffs);
    std::vector<cv::Point2f> last_corners;
};
