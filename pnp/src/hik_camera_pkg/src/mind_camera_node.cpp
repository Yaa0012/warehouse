#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <chrono>
#include <cstring>
#include "CameraApi.h"

using namespace std::chrono_literals;

class MindCameraNode : public rclcpp::Node {
public:
    MindCameraNode() : Node("mind_camera_node") {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>("mind_camera/image_raw", 10);

        CameraSdkInit(1); 
        int iCameraCounts = 1;
        tSdkCameraDevInfo tCameraEnumList[2];
        CameraEnumerateDevice(tCameraEnumList, &iCameraCounts);
        if (iCameraCounts == 0) {
            RCLCPP_ERROR(this->get_logger(), "找不到迈德相机!");
            return;
        }

        CameraInit(&tCameraEnumList[0], -1, -1, &hCamera);
        
        //  强制设置输出为彩色 BGR8
        CameraSetIspOutFormat(hCamera, CAMERA_MEDIA_TYPE_BGR8);
        
        CameraPlay(hCamera);

        tSdkCameraCapbility tCapability;
        CameraGetCapability(hCamera, &tCapability);
        // 分配转换缓存区
        g_pRgbBuffer = (unsigned char*)malloc(tCapability.sResolutionRange.iHeightMax * tCapability.sResolutionRange.iWidthMax * 3);

        RCLCPP_INFO(this->get_logger(), "迈德全彩相机节点启动成功！");

        timer_ = this->create_wall_timer(30ms, std::bind(&MindCameraNode::grab_image, this));
    }

    ~MindCameraNode() {
        if (hCamera) {
            CameraUnInit(hCamera);
            free(g_pRgbBuffer);
            RCLCPP_INFO(this->get_logger(), "迈德相机已释放。");
        }
    }

private:
    void grab_image() {
        tSdkFrameHead sFrameInfo;
        BYTE* pbyBuffer = nullptr;
        
        if (CameraGetImageBuffer(hCamera, &sFrameInfo, &pbyBuffer, 1000) == CAMERA_STATUS_SUCCESS) {
            
            //  迈德特有的数据处理：把原始数据转成 RGB (存入 g_pRgbBuffer)
            CameraImageProcess(hCamera, pbyBuffer, g_pRgbBuffer, &sFrameInfo);

            // 用 CV_8UC3（3通道彩色）直接包裹处理后的内存
            cv::Mat img(sFrameInfo.iHeight, sFrameInfo.iWidth, CV_8UC3, g_pRgbBuffer);

            std_msgs::msg::Header header;
            header.stamp = this->now();
            header.frame_id = "mind_camera_link";

            auto msg = cv_bridge::CvImage(header, "bgr8", img).toImageMsg();
            publisher_->publish(*msg);

            CameraReleaseImageBuffer(hCamera, pbyBuffer);
        }
    }

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    
    CameraHandle hCamera = 0;
    unsigned char* g_pRgbBuffer = nullptr;
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MindCameraNode>());
    rclcpp::shutdown();
    return 0;
}
