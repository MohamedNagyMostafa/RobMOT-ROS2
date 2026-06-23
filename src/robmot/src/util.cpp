#ifndef UTIL_H_
#define UTIL_H_

#include <iostream>
#include <sys/stat.h>
#include "datatype/data_structure.cpp"
#include "calibration_module/PointCloudCalibration.h"
#include "config/config.h"
#include "memory_module/MemoryManagement.h"
#include <filesystem> // Requires C++17 or later
#include <eigen3/Eigen/src/Core/Matrix.h>

using namespace std;

struct Helper{

public:

    static void trajectoryValidationUpdate(Object& object)
    {
        if (object._3dBoxLiDAR && object._3dBoxLiDAR->found) {

            object.validationScore += std::max(object._3dBoxLiDAR->confidenceScore, 1.f) * exp(- object._3dBoxLiDAR->intervalTime) -  object._3dBoxLiDAR->intervalTime/std::max(object._3dBoxLiDAR->confidenceScore, 1.f);
        }
    }

};

#endif