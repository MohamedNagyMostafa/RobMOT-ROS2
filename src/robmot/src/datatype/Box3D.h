
#ifndef BOX3D_H
#define BOX3D_H

#include <Eigen/Dense>
#include "Box2D.h"

class Box3D {
public:
    Eigen::Vector3d location;
    Eigen::Vector3d estimatedLocation;
    Eigen::Matrix<double, 8, 3> corners;
    Eigen::Vector4d dim;

    Eigen::VectorXd stateEstimation; /// (px, py, vx, vy, ax, ay)

    bool found;
    int observationNumber;
    int lastObservation;
    float confidenceScore;
    float intervalTime;
    float rt;
    float alpha;

    Eigen::Vector<double, 4>  _2dBox;

    Box3D();

    Box3D(Eigen::Vector3d location, Eigen::Vector4d dim, Eigen::Matrix<double, 8, 3> corners);
};


#endif //BOX3D_H
