//
// Created by nagy on ١٢‏/٣‏/٢٠٢٢.
//

#include "PointCloudCalibration.h"
#include <rclcpp/rclcpp.hpp>



PointCloudCalibration::PointCloudCalibration(rclcpp::Node* parent)
        : Node("calibration_node"),
          tf_buffer_(parent->get_clock()),
          tf_listener_(tf_buffer_)
{
    std::cout<<"PointCloudCalibration initialized"<<std::endl;
}

void PointCloudCalibration::lidar2Cam(const Eigen::Vector3d &point, Eigen::Vector3d &camPoint, const rclcpp::Time &stamp, const std::string frameId) {
    try {
        // 1. Lookup the transform
        auto tf_msg = tf_buffer_.lookupTransform("camera_02", frameId, stamp, tf2::durationFromSec(0.1));
        // ... after lookupTransform ...
        Eigen::Isometry3d T_eigen = tf2::transformToEigen(tf_msg);
        std::cout << "--- TF Matrix (" << frameId << " to camera_02) ---" << std::endl;
        std::cout << T_eigen.matrix() << std::endl;
        std::cout << "------------------------------------------------" << std::endl;
        // 2. Prepare the input point in a ROS message format
        geometry_msgs::msg::PointStamped point_in;
        point_in.header.frame_id = frameId;
        point_in.header.stamp = stamp;
        point_in.point.x = point.x();
        point_in.point.y = point.y();
        point_in.point.z = point.z();

        std::cout<<"object on " << frameId << point<<std::endl;
        // 3. Transform directly using tf2
        geometry_msgs::msg::PointStamped point_out;
        tf2::doTransform(point_in, point_out, tf_msg);

        // 4. Assign results
        camPoint << point_out.point.x, point_out.point.y, point_out.point.z;
        std::cout<<"object on cam " << camPoint<<std::endl;

    } catch (tf2::TransformException &ex) {
        RCLCPP_ERROR(this->get_logger(), "TF Error: %s", ex.what());
    }
}
void PointCloudCalibration::lidar2World(const Eigen::Vector3d &point, Eigen::Vector3d &worldPoint, const rclcpp::Time &stamp, const std::string frameId)
{
    std::cout <<" Transform to world" << std::endl;

    try
    {
        std::cout<<"stamp is " << stamp.seconds()  << " . " << stamp.nanoseconds()<< std::endl;
        if (!tf_buffer_.canTransform("map", frameId, stamp, tf2::durationFromSec(1.0)))
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for transform map -> %s", frameId.c_str());
            return;
        }
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg = tf_buffer_.lookupTransform("map", frameId, stamp, tf2::durationFromSec(0.1));

        geometry_msgs::msg::PointStamped lidarPoint;
        lidarPoint.header.frame_id = frameId;
        lidarPoint.header.stamp = stamp;
        lidarPoint.point.x = point.x();
        lidarPoint.point.y = point.y();
        lidarPoint.point.z = point.z();

        Eigen::Isometry3d T_map_lidar = tf2::transformToEigen(tf_msg);
//
//        std::cout << "--- T_map_lidar Matrix ---" << std::endl;
//        std::cout << T_map_lidar.matrix() << std::endl;
//        std::cout << "--------------------------" << std::endl;

        // Perform the transformation
        // 1. Perform the math into a TEMPORARY local variable
        Eigen::Vector3d testResult = T_map_lidar * point;

//        std::cout << "Point : " << point << " -> Matrix Result : " << testResult << std::endl;

        // 2. Assign to the output reference
        worldPoint = testResult;

        std::cout<<"transformation succeeded"<<std::endl;

    }
    catch (tf2::TransformException &ex) {
        RCLCPP_ERROR(this->get_logger(), "Could not transform: %s", ex.what());
    }
    std::cout <<" Transform to world completed" << std::endl;

}


void PointCloudCalibration::world2Lidar(const Eigen::Vector3d& point, Eigen::Vector3d& lidarPoint, const rclcpp::Time &stamp, const std::string frameId)
{

    std::cout <<" Transform to world" << std::endl;

    try
    {
        std::cout<<"stamp is " << stamp.nanoseconds() << std::endl;
        if (!tf_buffer_.canTransform(frameId, "map", stamp, tf2::durationFromSec(1.0)))
        {
            RCLCPP_WARN(this->get_logger(), "Waiting for transform map -> %s", frameId.c_str());
            return;
        }
        geometry_msgs::msg::TransformStamped tf_msg;
        tf_msg = tf_buffer_.lookupTransform(frameId, "map", stamp, tf2::durationFromSec(0.1));

        Eigen::Vector3d worldPoint(point.x(), point.y(), point.z());
        Eigen::Isometry3d T_lidar_map = tf2::transformToEigen(tf_msg);


        Eigen::Vector3d testResult = T_lidar_map * worldPoint;


        // 2. Assign to the output reference
        lidarPoint = testResult;


    }
    catch (tf2::TransformException &ex) {
        RCLCPP_ERROR(this->get_logger(), "Could not transform: %s", ex.what());
    }
    std::cout <<" Transform to world completed" << std::endl;
}

void PointCloudCalibration::objectsProjectionToWorld(std::vector<std::unique_ptr<Object>> &objects, const rclcpp::Time &stamp, const std::string frameId)
{
    for(auto& object: objects)
    {
        if(object->_3dBoxLiDAR->found)
        {
//             std::cout<<"object lidar "<< object->_3dBoxLiDAR->location(0) << " " << object->_3dBoxLiDAR->location(1) << " " << object->_3dBoxLiDAR->location(2)<<std::endl;
            lidar2World(object->_3dBoxLiDAR->location, object->_3dBoxLiDAR->location, stamp, frameId);
//             std::cout<<"object world "<< object->_3dBoxLiDAR->location(0) << " " << object->_3dBoxLiDAR->location(1) << " " << object->_3dBoxLiDAR->location(2)<<std::endl;
            // int x;
            // std::cin>>x;
        }

    }
}