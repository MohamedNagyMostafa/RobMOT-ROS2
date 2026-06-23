//
// Created by mohamed-nagy on 1/30/26.
//

#ifndef TRACKING_3D_BOX2D_H
#define TRACKING_3D_BOX2D_H


struct Box2D {
    Eigen::Vector<double, 4> boundingBox;

    bool found = false;
    float intervalTime;

    int observationNumber;
    int lastObservation;
    float confidenceScore;



    Box2D() : intervalTime(0), confidenceScore(0) {
        found = true;
        observationNumber = 0;
        lastObservation = 0;

    }

    ~Box2D() {

    }

};
#endif