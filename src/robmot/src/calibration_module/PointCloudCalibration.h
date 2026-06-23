#ifndef TRACKING_3D_POINTCLOUDCALIBRATION_H
#define TRACKING_3D_POINTCLOUDCALIBRATION_H

#include <iostream>
#include <fstream>

#include "../datatype/data_structure.cpp"
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
/**
 * @class @PointCloudCalibration responsible for calibration between Camera and LiDAR sensors,
 *  and assign PointClouds for 2D detected objects.
 */
class PointCloudCalibration : public rclcpp::Node {

private:

    bool transform(const std::string &source,
                     const std::string &target,
                     const geometry_msgs::msg::Pose &in,
                     geometry_msgs::msg::Pose &out)
    {
        try
        {
            auto tf = tf_buffer_.lookupTransform(
                target,
                source,
                tf2::TimePointZero);
            tf2::doTransform(in, out, tf);
            return true;
        }
        catch (const tf2::TransformException &ex)
        {
            RCLCPP_WARN(this->get_logger(), "TF Error: %s", ex.what());
            return false;
        }
    }

    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_;

public:
    /**
     * @PointCloudCalibration constructor to load calibration parameters from files, and prepare
     * calibration matrices.
     * @param calibrationPath calibration files path.
     */
    PointCloudCalibration(rclcpp::Node* parent);
    PointCloudCalibration() = default;


    /**
     * Transform into 2D Bounding box
     */

    void boundingBoxProjection(std::vector<std::unique_ptr<Object>>& objects, const cv::Mat& img = cv::Mat(), bool estimation = false, bool isWaymo = false);

    void cam2LiDAR(Eigen::Vector3d& point);

    void LiDAR2cam(Eigen::Vector3d& point);
    void lidar2Cam(const Eigen::Vector3d &point, Eigen::Vector3d &camPoint, const rclcpp::Time &stamp, const std::string frameId);

    void lidar2World(const Eigen::Vector3d& point, Eigen::Vector3d& worldPoint, const rclcpp::Time &stamp, const std::string frameId);


    void world2Lidar(const Eigen::Vector3d& worldPoint, Eigen::Vector3d& lidarPoint, const rclcpp::Time &stamp, const std::string frameId);

    void objectsProjectionToWorld(std::vector<std::unique_ptr<Object>>& objects, const rclcpp::Time &stamp, const std::string frameId);

    void updateWorldMat(std::string currentTimeStamp);
};


#endif //TRACKING_3D_POINTCLOUDCALIBRATION_H
