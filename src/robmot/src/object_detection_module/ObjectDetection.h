//
// Created by nagy on ١١‏/٣‏/٢٠٢٢.
//

#ifndef TRACKING_3D_OBJECTDETECTION_H
#define TRACKING_3D_OBJECTDETECTION_H

#include <iostream>
#include <vector>
#include <opencv2/highgui.hpp>
#include <opencv2/dnn.hpp>
#include <fstream>
#include <istream>
#include "../association_module/ObjectAssociation.h"
#include "../tracking_module/KF_Tracking.h"
#include "rclcpp/rclcpp.hpp"
#include "autoware_perception_msgs/msg/detected_objects.hpp"
#include "../datatype/data_structure.cpp"
#include "../memory_module/MemoryManagement.h"
#include "../calibration_module/PointCloudCalibration.h"
#include "robmot_msgs/msg/tracked_objects.hpp"
#include "robmot_msgs/msg/tracked_object.hpp"
#include <visualization_msgs/msg/marker_array.hpp>

class ObjectDetection : public rclcpp::Node{
public:
    std::vector<std::unique_ptr<Object>> objects;

    struct PreIdentifiedData
    {
        int frameId;
        std::vector<std::vector<float>> boundingBoxes;

        PreIdentifiedData(int frameId)
        {
            this->frameId = frameId;
        }
    };


    struct Device
    {
        static const int GPU = 0x1;
        static const int CPU = 0x2;
    };

    enum DetectorType{
        YOLO_DETECTION,
        SEG_DETECTION,
        PRE_IDENTIFIED
    };


    enum Class
    {
        PERSON,
        BYCYCLE,
        CAR,
        MOTORBIKE,
        BUS =5,
        TRUCK = 7
    };


    ObjectDetection(std::string& rosTopic);

    ~ObjectDetection()=default;

    void detectionCallback(const autoware_perception_msgs::msg::DetectedObjects::SharedPtr msg);

private:
    rclcpp::Subscription<autoware_perception_msgs::msg::DetectedObjects>::SharedPtr _subscription;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr _viz_publisher;
    rclcpp::Publisher<robmot_msgs::msg::TrackedObjects>::SharedPtr _publisher;

    std::unique_ptr<Box3D> get3DBoundingBox(float h, float w, float l, float x, float y, float z, float r);

    static Eigen::Matrix2d createDMatrix() {
        Eigen::Matrix2d D;
        D << selectedDetector_3D->getXVar(), 0,
             0, selectedDetector_3D->getYVar();
        return D;
    }

    /// Tracking Settings
    double _dt;
    float  _qv, _qa, _qj;
    int currentFrameIdx;
    Eigen::Matrix<double, 2, 2> _D;


    MemoryManagement memoryManagement;
    PointCloudCalibration pointCloudCalibration;
    KF_Tracking kf_tracker;

    std::vector<int> confirmedObjects;

    rclcpp::Time _last_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time _current_time{0, 0, RCL_ROS_TIME};
};


#endif //TRACKING_3D_OBJECTDETECTION_H
