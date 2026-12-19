#include "armor_detector_core/armor_detector.hpp" 
#include <opencv2/calib3d.hpp>
ArmorDetector::ArmorDetector() {
    // 初始化
}

cv::Mat ArmorDetector::detect(const cv::Mat& src) {
    last_corners.clear();
    cv::Mat draw_img = src.clone();

    // 1. 转 HSV
    cv::Mat hsv;
    cv::cvtColor(src, hsv, cv::COLOR_BGR2HSV);

    // 2. 颜色提取
    cv::Mat mask_red1, mask_red2, mask_blue;
    // 红色：饱和度S提高到 140，亮度V提高到 140
    cv::inRange(hsv, cv::Scalar(0, 140, 140), cv::Scalar(10, 255, 255), mask_red1);
    cv::inRange(hsv, cv::Scalar(170, 140, 140), cv::Scalar(180, 255, 255), mask_red2);
// 蓝色：同样收紧，去掉灰白反光
    cv::inRange(hsv, cv::Scalar(100, 140, 140), cv::Scalar(130, 255, 255), mask_blue);
    cv::Mat mask_red, mask_all;
    cv::bitwise_or(mask_red1, mask_red2, mask_red); 
    cv::bitwise_or(mask_red, mask_blue, mask_all); 

    // 3. 形态学
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));
    cv::morphologyEx(mask_all, mask_all, cv::MORPH_CLOSE, kernel);

    // 4. 找轮廓
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask_all, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    // 5. 过滤灯条
    std::vector<cv::RotatedRect> light_bars;
    for (const auto& contour : contours) {
        cv::RotatedRect rect = cv::minAreaRect(contour);
        
        float width = rect.size.width;
        float height = rect.size.height;
        float area = width * height;
        float max_len = std::max(width, height);
        float min_len = std::min(width, height);
        float aspect_ratio = max_len / min_len;

        // 面积太小或太大都过滤（根据你实机分辨率1280x1024，灯条面积应该比小图大）
        if (area < 80.0f || area > 5000.0f) continue;
// 长宽比必须像灯条：长至少是宽的 2.5 倍
        if (aspect_ratio < 2.5f || aspect_ratio > 12.0f) continue;
// 最窄边不能太细
        if (min_len < 4.0f) continue;

        light_bars.push_back(rect);
    }

    // 6. 两两配对并标记
    for (size_t i = 0; i < light_bars.size(); i++) {
        for (size_t j = i + 1; j < light_bars.size(); j++) {
            cv::RotatedRect& l1 = light_bars[i];
            cv::RotatedRect& l2 = light_bars[j];

            float h1 = std::max(l1.size.width, l1.size.height);
            float h2 = std::max(l2.size.width, l2.size.height);
            if (std::abs(h1 - h2) / std::min(h1, h2) > 0.2f) continue;

            float dist = cv::norm(l1.center - l2.center);
            if (dist > 4.0f * std::max(h1, h2)) continue;
            if (dist < 1.0f * std::max(h1, h2)) continue;

            float angle1 = l1.angle; if (angle1 > 45.0f) angle1 -= 90.0f;
            float angle2 = l2.angle; if (angle2 > 45.0f) angle2 -= 90.0f;
            if (std::abs(angle1 - angle2) > 10.0f) continue;

            float w_h_ratio = dist / h1;
            if (w_h_ratio < 1.0f || w_h_ratio > 3.5f) continue;

            cv::Point2f pts1[4], pts2[4];
            l1.points(pts1);
            l2.points(pts2);

            bool is_left = (l1.center.x < l2.center.x);
            cv::RotatedRect& left_light = is_left ? l1 : l2;
            cv::RotatedRect& right_light = is_left ? l2 : l1;

            cv::Point2f left_pts[4], right_pts[4];
            left_light.points(left_pts);
            right_light.points(right_pts);

            cv::Point2f armor_pts[4];
            
            armor_pts[0] = (left_pts[0].y < left_pts[1].y) ? left_pts[0] : left_pts[1];
            if (left_pts[2].y < armor_pts[0].y) armor_pts[0] = left_pts[2];
            if (left_pts[3].y < armor_pts[0].y) armor_pts[0] = left_pts[3];

            armor_pts[1] = (right_pts[0].y < right_pts[1].y) ? right_pts[0] : right_pts[1];
            if (right_pts[2].y < armor_pts[1].y) armor_pts[1] = right_pts[2];
            if (right_pts[3].y < armor_pts[1].y) armor_pts[1] = right_pts[3];

            armor_pts[2] = (right_pts[0].y > right_pts[1].y) ? right_pts[0] : right_pts[1];
            if (right_pts[2].y > armor_pts[2].y) armor_pts[2] = right_pts[2];
            if (right_pts[3].y > armor_pts[2].y) armor_pts[2] = right_pts[3];

            armor_pts[3] = (left_pts[0].y > left_pts[1].y) ? left_pts[0] : left_pts[1];
            if (left_pts[2].y > armor_pts[3].y) armor_pts[3] = left_pts[2];
            if (left_pts[3].y > armor_pts[3].y) armor_pts[3] = left_pts[3];

            for (int k = 0; k < 4; k++) {
                cv::line(draw_img, armor_pts[k], armor_pts[(k + 1) % 4], cv::Scalar(0, 255, 255), 2);
                cv::putText(draw_img, std::to_string(k), armor_pts[k] + cv::Point2f(5, -5), 
                            cv::FONT_HERSHEY_SIMPLEX, 0.8, cv::Scalar(0, 0, 255), 2);
                last_corners.push_back(armor_pts[k]); 
            }
        }
    }
    return draw_img;
}
// PnP 解算：根据2D点算3D位姿
PoseResult ArmorDetector::solvePose(const std::vector<cv::Point2f>& corners_2d,
                                    const cv::Mat& camera_matrix,
                                    const cv::Mat& dist_coeffs) {
    PoseResult result;
    if (corners_2d.size() != 4) return result;

    // 装甲板真实物理尺寸：宽 0.135m，高 0.055m
    // 3D参考点必须和 2D 点的顺序严格一致（0:左上, 1:右上, 2:右下, 3:左下）
    // 这里定义在装甲板坐标系下，原点在中心，Z=0平面
    float half_w = 0.135f / 2.0f;
    float half_h = 0.055f / 2.0f;
    std::vector<cv::Point3f> object_points = {
        cv::Point3f(-half_w,  half_h, 0.0f), // 0 左上
        cv::Point3f( half_w,  half_h, 0.0f), // 1 右上
        cv::Point3f( half_w, -half_h, 0.0f), // 2 右下
        cv::Point3f(-half_w, -half_h, 0.0f)  // 3 左下
    };

    cv::Mat rvec, tvec;
    // 调用 solvePnP (默认使用迭代法，精度高)
    bool success = cv::solvePnP(object_points, corners_2d, camera_matrix, dist_coeffs, rvec, tvec);
    if (!success) return result;

    result.rvec = cv::Vec3d(rvec.at<double>(0), rvec.at<double>(1), rvec.at<double>(2));
    result.tvec = cv::Vec3d(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
    result.valid = true;

    // 计算重投影误差：把 3D 点投影回图像，对比2D点
    std::vector<cv::Point2f> projected;
    cv::projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs, projected);
    
    double err_sum = 0;
    for (int i = 0; i < 4; i++) {
        err_sum += cv::norm(corners_2d[i] - projected[i]);
    }
    result.reproj_error = err_sum / 4.0; // 平均误差（像素）

    return result;
}
