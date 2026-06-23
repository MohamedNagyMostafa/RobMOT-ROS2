#include "ObjectDetection.h"


ObjectDetection::ObjectDetection(std::string& rosTopic) : Node(
"object_tracking_node"),_dt( 1./ 10.),_qv(selectedMotionModel->getVelQ()),
    _qa(selectedMotionModel->getAccQ()),
    _qj(selectedMotionModel->getJerkQ()),
    _D(createDMatrix()),
    pointCloudCalibration(this),
    kf_tracker(_dt, _qa, _qv, _qj, _D),
    memoryManagement(MemoryManagement(false))
{
    rclcpp::QoS qos(10);
    qos.reliable();
    _publisher = this->create_publisher<robmot_msgs::msg::TrackedObjects>(
    "tracked_objects", qos);
    _viz_publisher = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "tracked_objects_viz", qos);

    _subscription = this->create_subscription<autoware_perception_msgs::msg::DetectedObjects>(rosTopic,
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable(),
        std::bind(&ObjectDetection::detectionCallback, this, std::placeholders::_1)
    );


}

std::vector<Eigen::Vector2d> getBEVPolygon(const Box3D* box) {
    std::vector<Eigen::Vector2d> poly;

    for (int i = 4; i < 8; ++i) {
        poly.emplace_back(
                box->corners(i, 0) + box->location(0),
                box->corners(i, 1) + box->location(1)
        );
    }

    return poly;
}
bool overlapOnAxis(const std::vector<Eigen::Vector2d>& a,
                   const std::vector<Eigen::Vector2d>& b,
                   const Eigen::Vector2d& axis) {

    double minA = a[0].dot(axis), maxA = minA;
    for (const auto& p : a) {
        double proj = p.dot(axis);
        minA = std::min(minA, proj);
        maxA = std::max(maxA, proj);
    }

    double minB = b[0].dot(axis), maxB = minB;
    for (const auto& p : b) {
        double proj = p.dot(axis);
        minB = std::min(minB, proj);
        maxB = std::max(maxB, proj);
    }

    return !(maxA < minB || maxB < minA);
}

bool isBEVOverlapping(const Box3D* a, const Box3D* b) {
    auto polyA = getBEVPolygon(a);
    auto polyB = getBEVPolygon(b);

    // Check axes from both polygons
    for (int i = 0; i < 4; ++i) {
        Eigen::Vector2d edge = polyA[(i+1)%4] - polyA[i];
        Eigen::Vector2d axis(-edge.y(), edge.x());

        if (!overlapOnAxis(polyA, polyB, axis))
            return false;
    }

    for (int i = 0; i < 4; ++i) {
        Eigen::Vector2d edge = polyB[(i+1)%4] - polyB[i];
        Eigen::Vector2d axis(-edge.y(), edge.x());

        if (!overlapOnAxis(polyA, polyB, axis))
            return false;
    }

    return true;
}
void ObjectDetection::detectionCallback(const autoware_perception_msgs::msg::DetectedObjects::SharedPtr msg) {
    currentFrameIdx++;
    std::cout <<" New msg recieved"<<std::endl;

     rclcpp::Time current_time = msg->header.stamp;

     if (_last_time.nanoseconds() != 0) {
         double dt = (current_time - _last_time).seconds();
         std::cout<<"diff time "<<dt<<std::endl;
         if (dt > 0.0 && dt < 1.0) {
             kf_tracker.set_dt(dt);
         }
     }

     _last_time = current_time;
    auto t_start = std::chrono::high_resolution_clock::now();


    for (const auto& obj : msg->objects) {
        if (obj.classification.at(0).label != 1)
            continue;
        const auto& pos = obj.kinematics.pose_with_covariance.pose.position;
        if (std::abs(pos.x) < 1.0 && std::abs(pos.y) < 1.0) {
            continue;
        }
        const auto& ori = obj.kinematics.pose_with_covariance.pose.orientation;


        const auto& dims = obj.shape.dimensions;
        double siny_cosp = 2 * (ori.w * ori.z + ori.x * ori.y);
        double cosy_cosp = 1 - 2 * (ori.y * ori.y + ori.z * ori.z);
        double yaw = std::atan2(siny_cosp, cosy_cosp);

        double ry = -yaw - (M_PI / 2.0);
        while (ry <= -M_PI) ry += 2.0 * M_PI;
        while (ry >  M_PI) ry -= 2.0 * M_PI;

        std::unique_ptr<Box3D>_3dBoxLiDAR;

        _3dBoxLiDAR = this->get3DBoundingBox(dims.z, dims.y, dims.x, pos.x, pos.y,pos.z,yaw);
        _3dBoxLiDAR->found = true;
        _3dBoxLiDAR->observationNumber += 1;
        _3dBoxLiDAR->rt = yaw;
        _3dBoxLiDAR->confidenceScore = obj.existence_probability * 10.;

        if(_3dBoxLiDAR->confidenceScore  <parameters::selectedDetector_3D->getConfThConfirmed()) continue; // lowest threshold
        bool pass = false;
        for( auto& savedObject : memoryManagement.getSavedObjects())
        {
            if (!savedObject->_3dBoxLiDAR) continue;
            if(sqrt(pow(savedObject->_3dBoxLiDAR->stateEstimation(0) - _3dBoxLiDAR->location(0), 2) + pow(savedObject->_3dBoxLiDAR->stateEstimation(1) - _3dBoxLiDAR->location(1), 2)) < parameters::selectedDetector_3D->getEclTh() && savedObject->isConfirmed)
            {
                pass = true;
                break;
            }
        }
        if(_3dBoxLiDAR->confidenceScore < selectedDetector_3D->getConfTh()&& !pass ) continue;

        bool overlaps_existing = false;

        for (const auto& existingObj : objects) {
            if (!existingObj->_3dBoxLiDAR) continue;

            if (isBEVOverlapping(existingObj->_3dBoxLiDAR, _3dBoxLiDAR.get())) {
                if(_3dBoxLiDAR->confidenceScore > existingObj->_3dBoxLiDAR->confidenceScore){
                    delete existingObj->_3dBoxLiDAR;
                    existingObj->_3dBoxLiDAR = _3dBoxLiDAR.release();
                }
                overlaps_existing = true;
                break;
            }
        }
        if (overlaps_existing) {
            std::cout << "Overlap detected → skipping\n";
            continue;
        }
        std::unique_ptr<Object> objectT = std::make_unique<Object>();
        objectT->_3dBoxLiDAR = _3dBoxLiDAR.release();

        {

            std::cout<<"new object is found"<<std::endl;
            std::cout<<"confidence: "<<objectT->_3dBoxLiDAR->confidenceScore<<std::endl;

            objects.emplace_back(objectT.release());
        }
    }

    pointCloudCalibration.objectsProjectionToWorld(objects, msg.get()->header.stamp, msg.get()->header.frame_id);
    std::map<int, int> matches;
    ObjectAssociation::runAssociation(objects,
                                      memoryManagement.getSavedObjects(),
                                      matches,
                                      {ObjectAssociation::AssociationType::LIDAR_3D_ASSOCIATION},
                                      {selectedDetector_3D->getEclTh()},
                                      false
                    );

    // // /// Memory Update ..
    memoryManagement.updateAssociatedObjects(matches, objects, currentFrameIdx, false);


    kf_tracker.run({KF_Tracking::Type::KALMAN_FILTER_3D_LIDAR}, memoryManagement.getSavedObjects(), pointCloudCalibration, currentFrameIdx);


    // Publish Tracking
    robmot_msgs::msg::TrackedObjects trackedObjectMsg;
    trackedObjectMsg.header.frame_id = msg->header.frame_id;
    trackedObjectMsg.header.stamp.nanosec = msg->header.stamp.nanosec;

    // Clear previous markers
    visualization_msgs::msg::Marker clear_marker;
    clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    visualization_msgs::msg::MarkerArray viz_msg;
    viz_msg.markers.push_back(clear_marker);


    static const std::vector<std::pair<int, int>> edges = {
            {0,1}, {1,2}, {2,3}, {3,0},
            {4,5}, {5,6}, {6,7}, {7,4},
            {0,4}, {1,5}, {2,6}, {3,7}
    };

    memoryManagement.updateObjectStatus(currentFrameIdx, confirmedObjects);

    for (auto& object : memoryManagement.getSavedObjects())
    {
        Eigen::Vector3d lidarLoc, worldLoc;
        worldLoc << object->_3dBoxLiDAR->estimatedLocation(0), object->_3dBoxLiDAR->estimatedLocation(1), object->_3dBoxLiDAR->estimatedLocation(2);
        pointCloudCalibration.world2Lidar(worldLoc, lidarLoc,msg->header.stamp,msg->header.frame_id);

        robmot_msgs::msg::TrackedObject trackedObject;

        // Set object data to publish

        trackedObject.track_id      = object->trackId;
        trackedObject.is_confirmed  = object->isConfirmed;
        trackedObject.found         = object->_3dBoxLiDAR->found;
        trackedObject.validation_score = object->validationScore;

        trackedObject.location = {lidarLoc[0],
                                  lidarLoc[1],
                                  lidarLoc[2]};


        for (size_t i = 0; i < 8; ++i) {
            trackedObject.corners[i*3 + 0] = object->_3dBoxLiDAR->corners(i,0);
            trackedObject.corners[i*3 + 1] = object->_3dBoxLiDAR->corners(i,1);
            trackedObject.corners[i*3 + 2] = object->_3dBoxLiDAR->corners(i,2);
        }

        if(Settings::activateVisualizationNode){
            visualization_msgs::msg::Marker text_marker;
            visualization_msgs::msg::Marker movement_marker;

            movement_marker.header = msg->header;
            movement_marker.ns = "velocity";
            movement_marker.id = object->trackId;
            movement_marker.type = visualization_msgs::msg::Marker::ARROW;
            movement_marker.action = visualization_msgs::msg::Marker::ADD;

            float vx = object->dynamicMotionModel.getMotionDynamicsVector()[2], vy = object->dynamicMotionModel.getMotionDynamicsVector()[3];
            double speed = std::sqrt(vx * vx + vy *vy);

            Eigen::Vector2d dir(object->_3dBoxLiDAR->stateEstimation(3), -object->_3dBoxLiDAR->stateEstimation(2));
            double length = std::clamp(speed * 2., 0.1, 1.);

            if (dir.norm() > 1e-3)
                dir.normalize();

            geometry_msgs::msg::Point start, end;
            start.x = lidarLoc(0);
            start.y = lidarLoc(1);
            start.z = lidarLoc(2) + 0.5;

            end.x = start.x + dir(0) * length;
            end.y = start.y + dir(1) * length;
            end.z = start.z;

            movement_marker.points.push_back(start);
            movement_marker.points.push_back(end);

            movement_marker.scale.x = 0.2;  // shaft
            movement_marker.scale.y = 0.4;  // head
            movement_marker.scale.z = 0.4;

            movement_marker.color.r = std::min(1.0, speed / 10.0);
            movement_marker.color.g = 1.0 - movement_marker.color.r;
            movement_marker.color.b = 0.0;
            movement_marker.color.a = 1.0;


            visualization_msgs::msg::Marker marker;
            marker.header.frame_id = msg->header.frame_id;
            marker.header.stamp = msg->header.stamp;
            marker.ns = "tracked_boxes";
            marker.id = object->trackId;
            marker.type = visualization_msgs::msg::Marker::LINE_LIST;
            marker.action = visualization_msgs::msg::Marker::ADD;

            visualization_msgs::msg::Marker uncertainty_marker;
            uncertainty_marker.header.frame_id = msg->header.frame_id;
            uncertainty_marker.header.stamp = msg->header.stamp;
            uncertainty_marker.ns = "uncertainty_ellipse";
            uncertainty_marker.id = object->trackId;
            uncertainty_marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
            uncertainty_marker.action = visualization_msgs::msg::Marker::ADD;
            uncertainty_marker.pose.orientation.w = 1.0;

            uncertainty_marker.color.r = 1.0;
            uncertainty_marker.color.g = 0.0;
            uncertainty_marker.color.b = 0.0;
            uncertainty_marker.color.a = 0.4;
            uncertainty_marker.scale.x = 1.0;
            uncertainty_marker.scale.y = 1.0;
            uncertainty_marker.scale.z = 1.0;


            double sigma_x = object->getCovariance()(0,0);
            double sigma_y = object->getCovariance()(1,1);

            int num_points = 40;
            double z_bottom = lidarLoc(2) - object->_3dBoxLiDAR->dim(2)/2.0;

            std::vector<geometry_msgs::msg::Point> perimeter;
            for (int i = 0; i < num_points; ++i) {
                double theta = 2.0 * M_PI * i / num_points;
                geometry_msgs::msg::Point pt;
                pt.x = lidarLoc(0) + sigma_x * cos(theta);
                pt.y = lidarLoc(1) + sigma_y * sin(theta);
                pt.z = z_bottom;
                perimeter.push_back(pt);
            }


            geometry_msgs::msg::Point center;
            center.x = lidarLoc(0);
            center.y = lidarLoc(1);
            center.z = z_bottom;

            for (int i = 0; i < num_points; ++i) {
                // Triangle vertices: center, current, next
                uncertainty_marker.points.push_back(center);
                uncertainty_marker.points.push_back(perimeter[i]);
                uncertainty_marker.points.push_back(perimeter[(i+1) % num_points]);
            }

            // Visual Style
            marker.scale.x = 0.1;
            marker.color.a = 0.8;

            if (object->_3dBoxLiDAR->found) {
                if(speed < 0.5){
                    marker.color.g = 0.0; marker.color.r = 0.0;marker.color.b = 1.0;
                }else{
                    marker.color.g = 1.0; marker.color.r = 0.0;
                }
            } else {
                marker.color.g = 1.0; marker.color.r = 1.0;
            }

            marker.pose.orientation.w = 1.0;

            visualization_msgs::msg::Marker solid_box;
            solid_box.header.frame_id = msg->header.frame_id;
            solid_box.header.stamp = msg->header.stamp;
            solid_box.ns = "solid_boxes";
            solid_box.id = object->trackId;
            solid_box.type = visualization_msgs::msg::Marker::CUBE;
            solid_box.action = visualization_msgs::msg::Marker::ADD;


            text_marker.header.frame_id = msg->header.frame_id;
            text_marker.header.stamp = msg->header.stamp;
            text_marker.ns = "tracked_ids";
            text_marker.id = object->trackId; // IDs are unique within a namespace
            text_marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            text_marker.action = visualization_msgs::msg::Marker::ADD;


            // Position the text slightly above the object center
            text_marker.pose.position.x = lidarLoc(0);
            text_marker.pose.position.y = lidarLoc(1);
            text_marker.pose.position.z = lidarLoc(2) + 1.0;

            solid_box.pose.position.x = lidarLoc(0);
            solid_box.pose.position.y = lidarLoc(1);
            solid_box.pose.position.z = lidarLoc(2);
            tf2::Quaternion q;
            q.setRPY(0, 0, object->_3dBoxLiDAR->rt);
            solid_box.pose.orientation = tf2::toMsg(q);

            float l = object->_3dBoxLiDAR->dim(0);
            float w = object->_3dBoxLiDAR->dim(1);
            float h = object->_3dBoxLiDAR->dim(2);
            solid_box.scale.x = l;
            solid_box.scale.y = w;
            solid_box.scale.z = h;

            solid_box.color = marker.color;
            solid_box.color.a = 0.2;

            text_marker.scale.z = 1.;
            text_marker.color.a = 1.0;
            if(object->isConfirmed){
                text_marker.color.r = 0.0; text_marker.color.g = 1.0; text_marker.color.b = 0.0;
                text_marker.text = "ID: " + std::to_string(object->trackId);

            }else{
                text_marker.color.r = 1.0; text_marker.color.g = 0.0; text_marker.color.b = 0.0;
                float confPercentage = std::max(0., object->validationScore / selectedDetector_3D->getGhostRemTh() * 100.);
                std::ostringstream oss;
                oss << std::fixed << std::setprecision(1) << confPercentage;

                text_marker.text = "ID: " + std::to_string(object->trackId) +
                                   " | " + oss.str() + "%";

            }


            for (const auto& edge : edges)
            {
                geometry_msgs::msg::Point p1, p2;


                p1.x = object->_3dBoxLiDAR->corners(edge.first, 0) + lidarLoc(0);
                p1.y = object->_3dBoxLiDAR->corners(edge.first, 1) + lidarLoc(1);
                p1.z = object->_3dBoxLiDAR->corners(edge.first, 2) + lidarLoc(2);

                p2.x = object->_3dBoxLiDAR->corners(edge.second, 0) + lidarLoc(0);
                p2.y = object->_3dBoxLiDAR->corners(edge.second, 1) + lidarLoc(1);
                p2.z = object->_3dBoxLiDAR->corners(edge.second, 2) + lidarLoc(2);
                marker.points.push_back(p1);
                marker.points.push_back(p2);
            }

            viz_msg.markers.push_back(uncertainty_marker);
            viz_msg.markers.push_back(marker);
            viz_msg.markers.push_back(text_marker);
            viz_msg.markers.push_back(solid_box);
            viz_msg.markers.push_back(movement_marker);
        }

        trackedObjectMsg.objects.push_back(trackedObject);

        //reset
        if(object->_3dBoxLiDAR)
        {
            object->_3dBoxLiDAR->found  = false;
        }
        if(object->_2dBoxCam)
        {
            object->_2dBoxCam->found  = false;
        }


    }

    _publisher->publish(trackedObjectMsg);
    if(Settings::activateVisualizationNode) _viz_publisher->publish(viz_msg);



    objects.clear();

}

std::unique_ptr<Box3D> ObjectDetection::get3DBoundingBox(float h, float w, float l, float x, float y, float z, float r)  {
    Eigen::Matrix3d R;

    R << cos(r), -sin(r), 0.0,
         sin(r),  cos(r), 0.0,
         0.0,     0.0,    1.0;

    Eigen::Matrix<double, 3, 8> corners;

    corners <<
        l/2,  l/2, -l/2, -l/2,  l/2,  l/2, -l/2, -l/2,
        w/2, -w/2, -w/2,  w/2,  w/2, -w/2, -w/2,  w/2,
        h/2,  h/2,  h/2,  h/2, -h/2, -h/2, -h/2, -h/2;

    Eigen::Matrix<double, 3, 8> rotated_corners = R * corners;

    Eigen::Vector3d location;
    location << x, y, z;

    Eigen::Vector4d dim;
    dim << l, w, h, r;

    return std::make_unique<Box3D>(location, dim, rotated_corners.transpose());
}

