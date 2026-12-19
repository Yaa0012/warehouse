#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <armor_interfaces/msg/armor_detection.hpp>
#include <armor_detector_core/armor_detector.hpp>

class DetectorNode : public rclcpp::Node {
public:
    DetectorNode() : Node("armor_detector_node") {
        publisher_ = this->create_publisher<armor_interfaces::msg::ArmorDetection>("/armor_detection", 10);

        auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
        subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
            "/camera/image_raw", qos, std::bind(&DetectorNode::image_callback, this, std::placeholders::_1));

          // 加载标定文件
                // 直接硬编码写入标定数据（跳过不稳定的 YAML 读取）
        camera_matrix_ = (cv::Mat_<double>(3, 3) <<
            1317.30903,   0.0,       622.25814,
               0.0,     1316.1274,   502.40456,
               0.0,        0.0,         1.0);

        dist_coeffs_ = (cv::Mat_<double>(1, 5) <<
            -0.082789, 0.140001, -0.000354, 0.000132, 0.000000);

        RCLCPP_INFO(this->get_logger(), "相机内参已硬编码加载成功！");
    }

private:
    void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
        if (msg->data.empty()) return;

        try {
            cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
            cv::Mat img = cv_ptr->image;

            ArmorDetector detector;
            cv::Mat result_img = detector.detect(img);

            auto out_msg = armor_interfaces::msg::ArmorDetection();
            out_msg.header = msg->header;

            if (detector.last_corners.size() == 4) {
                PoseResult pose = detector.solvePose(detector.last_corners, camera_matrix_, dist_coeffs_);
                if (pose.valid) {
                    RCLCPP_INFO(this->get_logger(), 
                        "距离: %.3f 米 | 重投影误差: %.2f px | rvec: (%.2f, %.2f, %.2f)", 
                        pose.tvec[2], pose.reproj_error, 
                        pose.rvec[0], pose.rvec[1], pose.rvec[2]);
                }
            }

            publisher_->publish(out_msg);
            cv::imshow("Result", result_img);
            cv::waitKey(1);

        } catch (cv_bridge::Exception& e) {
            RCLCPP_ERROR(this->get_logger(), "cv_bridge 异常");
        }
    }

    rclcpp::Publisher<armor_interfaces::msg::ArmorDetection>::SharedPtr publisher_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
    cv::Mat camera_matrix_;
    cv::Mat dist_coeffs_;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DetectorNode>());
    rclcpp::shutdown();
    return 0;
}
