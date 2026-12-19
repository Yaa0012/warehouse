#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstring>
#include "MvCameraControl.h" 

using namespace std::chrono_literals;

class HikCameraNode : public rclcpp::Node {
public:
    HikCameraNode() : Node("hik_camera_node") {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>("camera/image_raw", 10);

        int nRet = MV_CC_Initialize();
        MV_CC_DEVICE_INFO_LIST stDeviceList;
        memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));
        
        nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
        if (nRet != MV_OK || stDeviceList.nDeviceNum == 0) {
            RCLCPP_ERROR(this->get_logger(), "找不到海康相机设备!");
            return;
        }

        nRet = MV_CC_CreateHandle(&handle_, stDeviceList.pDeviceInfo[0]);
        if (nRet != MV_OK) return;
        nRet = MV_CC_OpenDevice(handle_);
        if (nRet != MV_OK) return;

        //  强制设置为彩色输出格式 (BGR8)
        MV_CC_SetEnumValue(handle_, "PixelFormat", PixelType_Gvsp_BGR8_Packed);

        nRet = MV_CC_StartGrabbing(handle_);
        if (nRet != MV_OK) return;
        
        RCLCPP_INFO(this->get_logger(), "海康全彩相机节点启动成功！");

        timer_ = this->create_wall_timer(30ms, std::bind(&HikCameraNode::grab_image, this));
    }

    ~HikCameraNode() {
        if (handle_ != nullptr) {
            MV_CC_StopGrabbing(handle_);
            MV_CC_CloseDevice(handle_);
            MV_CC_DestroyHandle(handle_);
            RCLCPP_INFO(this->get_logger(), "海康相机已释放，安全退出。");
        }
        MV_CC_Finalize();
    }

private:
    void grab_image() {
        MV_FRAME_OUT stImageInfo;
        memset(&stImageInfo, 0, sizeof(MV_FRAME_OUT));
        int nRet = MV_CC_GetImageBuffer(handle_, &stImageInfo, 1000);
        
        if (nRet == MV_OK) {
            //  使用 cv::Mat 的 CV_8UC3（3通道彩色）直接接住海康的内存
            cv::Mat img(stImageInfo.stFrameInfo.nHeight, stImageInfo.stFrameInfo.nWidth, CV_8UC3, stImageInfo.pBufAddr);
            
            std_msgs::msg::Header header;
            header.stamp = this->now();
            header.frame_id = "camera_link";
            
            // 转换为 ROS 2 的 bgr8 彩色消息
            auto msg = cv_bridge::CvImage(header, "bgr8", img).toImageMsg();
            publisher_->publish(*msg);
            
            MV_CC_FreeImageBuffer(handle_, &stImageInfo);
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    void* handle_ = nullptr;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<HikCameraNode>());
    rclcpp::shutdown();
    return 0;
}
