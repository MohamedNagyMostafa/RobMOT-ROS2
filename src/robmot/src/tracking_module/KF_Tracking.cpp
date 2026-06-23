//
// Created by nagy on ٧‏/٦‏/٢٠٢٢.
//
#include <Eigen/Dense>

#include "KF_Tracking.h"
/**
 * initialize kalman filter gain parameters.
 * @param alpha parameter for object position
 * @param beta  parameter for object velocity
 * @param gamma parameter for object acceleration
 */

/**
 * apply kalman filter in 2D space, a 2D bounding box, on the given object, and update
 * state estimation.
 * @param object object to apply KF.
 */
void KF_Tracking::kalmanFilter2D(Object *object)
{


}


/**
 * apply kalman filter in 3D LiDAR space, a 3D bounding box, on the given object, and update
 * state estimation.
 * @param object object to apply KF.
 */
void KF_Tracking::kalmanFilter3D_LiDAR(Object *object, PointCloudCalibration& pointCloudCalibration, int& streamID) {
    auto pre_est = object->_3dBoxLiDAR->stateEstimation;

    // update state.
    if (object->_3dBoxLiDAR->found) {
//        std::cout<<"Current Object "<< object->trackId << " location is \n" << object->_3dBoxLiDAR->location<<std::endl;
        object->_3dBoxLiDAR->estimatedLocation  = object->_3dBoxLiDAR->location;
        Eigen::Vector2d z;
        // check first observation
        if (object->_3dBoxLiDAR->observationNumber == 1) {

            object->_3dBoxLiDAR->stateEstimation = object->_3dBoxLiDAR->stateEstimation.setZero();

            object->_3dBoxLiDAR->stateEstimation(0) = object->_3dBoxLiDAR->location(0);
            object->_3dBoxLiDAR->stateEstimation(1) = object->_3dBoxLiDAR->location(1);
//            object->_3dBoxLiDAR->stateEstimation(2) = (object->_3dBoxLiDAR->z_max +  object->_3dBoxLiDAR->z_min)/2.;


//            std::cout << "Object " << object->trackId << " has no estimation yet!\n"
//                      << "set estimation as location state \n" << object->_3dBoxLiDAR->stateEstimation << std::endl;

            z(0) = object->_3dBoxLiDAR->location(0);
            z(1) = object->_3dBoxLiDAR->location(1);
            Eigen::Matrix<double, 2, 2> R;
            R << parameters::selectedDetector_3D->getXVar(), 0,
                    0, parameters::selectedDetector_3D->getYVar();
            if(dynamic_cast<parameters::DynamicModel*>(parameters::selectedMotionModel.get())) {
                auto postZ = z + R.diagonal();


                object->dynamicMotionModel.addNewUpdatedMeasurement(postZ);

                object->dynamicMotionModel.motionDynamicsUpdate();

                auto adjustedMotionDynamics = object->dynamicMotionModel.motionDynamicsAdjustment();

                object->dynamicMotionModel.motionStateUpdate(adjustedMotionDynamics);

            }

        } else {


            z(0) = object->_3dBoxLiDAR->location(0);
            z(1) = object->_3dBoxLiDAR->location(1);

            //
            // std::cout << "Object " << object->trackId << " state before KF update \n "
            //           << object->_3dBoxLiDAR->location << std::endl;
            // int x;
            // std::cin >> x;
            // object->_3dBoxLiDAR->estimatedLocation << object->_3dBoxLiDAR->stateEstimation(0), object->_3dBoxLiDAR->stateEstimation(1), object->_3dBoxLiDAR->location(2);
                _kalmanFilter.update(
                         object->_3dBoxLiDAR->stateEstimation,
                         object->getCovariance(),
                         z,
                         object->trackId,
                         streamID,
                         object->_3dBoxLiDAR->location(2),
                         object
                 );
            // object->_3dBoxLiDAR->estimatedLocation << object->_3dBoxLiDAR->stateEstimation(0), object->_3dBoxLiDAR->stateEstimation(1), object->_3dBoxLiDAR->location(2);


//
//            std::cout << "Object " << object->trackId << " state after KF update \n "
//                      << object->_3dBoxLiDAR->stateEstimation << std::endl;

        }
    }
    else
    {
        std::cout<<"object" << object->trackId<< " is not found before pred " << object->_3dBoxLiDAR->estimatedLocation <<std::endl;
        object->_3dBoxLiDAR->estimatedLocation << object->_3dBoxLiDAR->stateEstimation(0), object->_3dBoxLiDAR->stateEstimation(1), object->_3dBoxLiDAR->estimatedLocation(2);
        std::cout<<"object" << object->trackId<< " is not found after pred " << object->_3dBoxLiDAR->estimatedLocation <<std::endl;

    }


    // if (object->_3dBoxLiDAR)
    //     CovarianceVisualization::objectVisualization(*object, pointCloudCalibration);

//
//    std::cout << "Object " << object->trackId << " has covariance \n " << object->getCovariance() << std::endl;
//    std::cout << "Object " << object->trackId << " state before KF prediction \n "
//              << object->_3dBoxLiDAR->stateEstimation << std::endl;



    // prediction state.
    _kalmanFilter.prediction(object->_3dBoxLiDAR->stateEstimation, object->getCovariance(), object);

//    std::cout << "Object " << object->trackId << " state after KF prediction \n "
//              << object->_3dBoxLiDAR->stateEstimation << std::endl;
//
//
//    std::cout << "Object " << object->trackId << " has covariance \n " << object->getCovariance() << std::endl;

}

void KF_Tracking::run(std::vector<KF_Tracking::Type>&& types,  std::vector<std::unique_ptr<Object>>& objects, PointCloudCalibration& pointCloudCalibration, int& streamId)
{
    for(auto type: types)
    {
        switch(type)
        {

            case Type::KALMAN_FILTER_3D_LIDAR:
                for(auto& object: objects)
                {
                    if(object->_3dBoxLiDAR) kalmanFilter3D_LiDAR(object.get(), pointCloudCalibration, streamId);
                }
                break;

            // case Type::KALMAN_FILTER_2D:
            //     for(auto object: objects)
            //     {
            //         if(object->_2dBox) kalmanFilter2D(object);
            //     }
            //     break;
        }
    }
}
