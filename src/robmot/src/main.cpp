#include <memory>
#include <string>
#include "object_detection_module/ObjectDetection.h"
#include "config/config.h"
#include <filesystem>
#include <rclcpp/rclcpp.hpp>


using namespace std;
namespace fs = std::filesystem;

int main(int argc, char* argv[]) {

    rclcpp::init(argc, argv);

    std::string objectDetectionTopic            = Settings::detectionTopic;


    auto objectDetector  = std::make_shared<ObjectDetection>(objectDetectionTopic);

    rclcpp::executors::MultiThreadedExecutor executor;


    executor.add_node(objectDetector);

    executor.spin();

    rclcpp::shutdown();
    return 0;
}


