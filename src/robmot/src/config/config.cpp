// parameters.h
#include "config.h"

#include <opencv2/highgui.hpp>

///=================== DO NOT CHANGE =======================///
float parameters::DynamicModel::getPosVar() const  {return .2;}
float parameters::DynamicModel::getVelVar() const  {return 3.;}
float parameters::DynamicModel::getAccVar() const  {return 4.;}
float parameters::DynamicModel::getJerkVar() const  {return 4.;}

float parameters::DynamicModel::getVelQ() const  {return 0.1;}
float parameters::DynamicModel::getAccQ() const  {return 0.01;}
float parameters::DynamicModel::getJerkQ() const  {return 0.001;}
float parameters::DynamicModel::getMemCov() const  {return 4.;}

Eigen::Vector<double, 8> parameters::DynamicModel::getMotionDynamicsFactor () const {
    Eigen::Vector<double, 8> factors;
    factors <<1., 1., 0.04 , 0.04, 0.6 , 0.6, 0.18, 0.18;
    return factors;
}
///========================================================///


//const char* parameters::Autoware::getDataset() const  { return "autware_det/"; } Only for finetune (You can remove this line)
/// Association distance in meters: Maximum distance to associate a detection with an estimation
float parameters::Autoware::getEclTh() const  { return 4.0f; }
/// A score where a trajectory is confrimed
float parameters::Autoware::getGhostRemTh() const  { return 40.0f; }
/// Only confirmed detections to pass.
float parameters::Autoware::getConfTh() const  { return 1.; }
/// Preventing detection overflow: minimum confidence to allow free-pass
float parameters::Autoware::getConfThConfirmed() const  { return .5; }
/// Detection noise (Do NOT Change unless different detector)
float parameters::Autoware::getXVar() const  { return 0.0186f; }
float parameters::Autoware::getYVar() const  { return 0.0054f; }
