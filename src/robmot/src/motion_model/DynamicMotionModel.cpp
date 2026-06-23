//
// Created by mohamed-nagy on 05/06/24.
//

#include "DynamicMotionModel.h"
#include "../config/config.h"

DynamicMotionModel::DynamicMotionModel()
{
    _motionDynamicsFactor = dynamic_cast<parameters::DynamicModel*>(parameters::selectedMotionModel.get())->getMotionDynamicsFactor();

    _motionDynamicsVector.setZero();
    _motionDynamicsVector(0) = 1.;
    _motionDynamicsVector(1) = 1.;

    _motionDynamicsState.setZero();
    _motionDynamicsState(0) = 1.;
    _motionDynamicsState(1) = 1.;

    // for virconv test 3 march 82%
    _windowHolderAccX = WindowHolder(18.); //
    _windowHolderVelX = WindowHolder(2.); //
    _windowHolderPosX = WindowHolder(14.); //36

    _windowHolderAccY = WindowHolder(18.); //
    _windowHolderVelY = WindowHolder(2.); //
    _windowHolderPosY = WindowHolder(14.); //36

};

void DynamicMotionModel::printSTD() const{
    std::cout << "change in pos: " << std::endl;
    _windowHolderPosX.print();
    std::cout << "change in vel: " << std::endl;
    _windowHolderVelX.print();
    std::cout << "chenge in acc: " << std::endl;
    _windowHolderAccX.print();
}

void DynamicMotionModel::motionDynamicsUpdate()
{
    double posDevX = _windowHolderPosX.getDeviation();
    double posDevY = _windowHolderPosY.getDeviation();
    double velDevX = _windowHolderVelX.getDeviation();
    double velDevY = _windowHolderVelY.getDeviation();
    double accDevX = _windowHolderAccX.getDeviation();
    double accDevY = _windowHolderAccY.getDeviation();

//    double posDevX = 0.;
//    double posDevY = 0.;
//    double velDevX = 0.;
//    double velDevY = 0.;
//    double jekDevX = 0.;
//    double jekDevY = 0.;

//    if(_windowHolderAccY.getDeviation() >=_motionDynamicsFactor(7)) jekDevY = velDevY = posDevY = 100.;
//    if(_windowHolderVelY.getDeviation() >=_motionDynamicsFactor(5)) velDevY = posDevY = 100.;
//    if(_windowHolderPosY.getDeviation() >=_motionDynamicsFactor(3)) posDevY = 100.;
//    if(_windowHolderAccX.getDeviation() >=_motionDynamicsFactor(6)) jekDevX = velDevX = posDevX = 100.;
//    if(_windowHolderVelX.getDeviation() >=_motionDynamicsFactor(4)) velDevX = posDevX = 100.;
//    if(_windowHolderPosX.getDeviation() >=_motionDynamicsFactor(2)) posDevX = 100.;
//    std::cout << "deviation "<< _windowHolderVelX.getDeviation() << std::endl;

    _motionDynamicsVector << 1.0, 1.0,
            posDevX, posDevY,
            velDevX, velDevY,
            accDevX, accDevY;
     std::cout<<"motion dynamics vector is "<<_motionDynamicsVector.transpose()<<std::endl;
    // std::cout<<"Motion Dynamics Update: \n" << _motionDynamicsVector<<std::endl;
}

Eigen::Vector<double, 8> DynamicMotionModel::getMotionDynamicsVector() const {
    return _motionDynamicsVector;
}

Eigen::Vector<double, 8> DynamicMotionModel::motionDynamicsAdjustment()
{
    Eigen::Vector<double, 8> motionDynamicsAdjVector;
    motionDynamicsAdjVector.setZero();

    motionDynamicsAdjVector = _motionDynamicsVector.cwiseQuotient(_motionDynamicsFactor);
    return std::move(motionDynamicsAdjVector);
}

void DynamicMotionModel::motionStateUpdate(Eigen::Vector<double, 8> &motionDynamicsAdjVector)
{
    Eigen::Vector<double, 8> onesVec;
    onesVec.setOnes();
    _motionDynamicsState = 0.5 * (onesVec + motionDynamicsAdjVector - (onesVec - motionDynamicsAdjVector).cwiseAbs());
    // std::cout <<"Current State Before :\n" << _motionDynamicsState<<"\n";
//    _motionDynamicsState(4) = (_motionDynamicsState(2) >= 1.0)?_motionDynamicsState(4): 0.;
//    _motionDynamicsState(5) = (_motionDynamicsState(3) >= 1.0)?_motionDynamicsState(5): 0.;
//    _motionDynamicsState(6) = (_motionDynamicsState(4) >= 1.0)?_motionDynamicsState(6): 0.;
//    _motionDynamicsState(7) = (_motionDynamicsState(5) >= 1.0)?_motionDynamicsState(7): 0.;
    // std::cout <<"Current State After :\n" << _motionDynamicsState<<"\n";

}

double DynamicMotionModel::addNewUpdatedMeasurement(Eigen::Vector2d measurement)
{
    // Add measurement to position.
    _windowHolderPosX.addNode(measurement(0));
    _windowHolderPosY.addNode(measurement(1));

    // Add velocity measurement.
    double preLastMeasurementX  = _windowHolderPosX.getValueFromLastAtIndex(1);
    double preLastMeasurementY  = _windowHolderPosY.getValueFromLastAtIndex(1);
    // Not sufficient to compute motion params for velocity.
    if(preLastMeasurementX == DynamicMotionModel::WindowHolder::NULL_)
        return 0;
    double lastMeasurementX     = _windowHolderPosX.getValueFromLastAtIndex(0);
    double lastMeasurementY     = _windowHolderPosY.getValueFromLastAtIndex(0);

    double velocityMeasurementX  = lastMeasurementX - preLastMeasurementX;
    double velocityMeasurementY  = lastMeasurementY - preLastMeasurementY;

    _windowHolderVelX.addNode(velocityMeasurementX);
    _windowHolderVelY.addNode(velocityMeasurementY);
    // std::cout<<"Velocity Wimdow:"<<std::endl;
    // _windowHolderVelX.print();
    // Add acceleration measurement.

    double prePreLastMeasurementX   = _windowHolderPosX.getValueFromLastAtIndex(2);
    double prePreLastMeasurementY   = _windowHolderPosY.getValueFromLastAtIndex(2);
    // Not sufficient to compute motion params for acceleration.
    if(prePreLastMeasurementX == DynamicMotionModel::WindowHolder::NULL_)
        return 0;
    double accelerationMeasurementX = lastMeasurementX - 2 * preLastMeasurementX + prePreLastMeasurementX;
    double accelerationMeasurementY = lastMeasurementY - 2 * preLastMeasurementY + prePreLastMeasurementY;

    _windowHolderAccX.addNode(accelerationMeasurementX);
    _windowHolderAccY.addNode(accelerationMeasurementY);

    return velocityMeasurementX;
}
// If occlusion happened, reset

