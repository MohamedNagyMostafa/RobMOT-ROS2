
#ifndef LIST_H_
#define LIST_H_
#include "../config/config.h"

#include <opencv2/core/mat.hpp>
#include <memory>
#include "../motion_model/DynamicMotionModel.h"

using namespace parameters;


struct Object{
    bool isConfirmed;
    std::string objectStatus;
    long trackId;
    float validationScore;

    DynamicMotionModel dynamicMotionModel;

    Box2D*  _2dBoxCam;
    Box3D*  _3dBoxLiDAR;


    std::vector<cv::Point> pointCloudsInPixels;

    Object()
    {
        // Only if it is a dynamic motion model.

        if(dynamic_cast<DynamicModel*>(selectedMotionModel.get()))
            dynamicMotionModel  = DynamicMotionModel();

        _3dBoxLiDAR         = nullptr;
        _2dBoxCam           = nullptr;
        trackId             = random();
        validationScore     = 0;
        isConfirmed         = false;
        initialCovariance();
    }

    ~Object()
    {
        if(!_3dBoxLiDAR)        delete _3dBoxLiDAR;
        if(!_2dBoxCam)        delete _2dBoxCam;
    }

    Eigen::Matrix<double, 8, 8>& getCovariance()
    {
        return estimationCovariance;
    }

    void setCovariance(Eigen::Matrix<double, 8, 8>&& covariance)
    {
        estimationCovariance = covariance;
    }
private:
    void initialCovariance()
    {
        double&& xVar       = selectedMotionModel->getPosVar();
        double&& yVar       = selectedMotionModel->getPosVar();
        double&& velXVar    = selectedMotionModel->getVelVar();
        double&& velYVar    = selectedMotionModel->getVelVar();
        double&& accXVar    = selectedMotionModel->getAccVar();
        double&& accYVar    = selectedMotionModel->getAccVar();
        double&& jerkXVar    = selectedMotionModel->getJerkVar();
        double&& jerkYVar    = selectedMotionModel->getJerkVar();

        estimationCovariance <<
                             xVar, 0, 0, 0, 0, 0,0,0,
                            0,  yVar, 0, 0, 0, 0,0,0,
                            0, 0, velXVar, 0, 0, 0,0,0,
                            0, 0, 0, velYVar, 0, 0,0,0,
                            0, 0, 0, 0, accXVar,0,0,0,
                            0, 0, 0, 0, 0, accYVar,0,0,
                            0, 0, 0, 0, 0,       0, jerkXVar, 0,
                            0, 0, 0, 0, 0,       0,        0, jerkYVar;

    }

    Eigen::Matrix<double, 8, 8> estimationCovariance;

};

#endif

