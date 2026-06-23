//
// Created by mohamed-nagy on 1/26/25.
//

#ifndef CONFIG_H
#define CONFIG_H
#pragma once
#include <map>
#include <memory>
#include <Eigen/Core>
#include <opencv2/core/types.hpp>
#include <utility>

#include "../datatype/Box3D.h"

namespace parameters
{
    struct Settings
    {
        constexpr static const bool  activateVisualizationNode              = true;
        constexpr static const char* detectionTopic                         =  "/perception/object_recognition/detection/objects";
        constexpr static const char* trackingTopic                          =  "/tracked_objects";
    };
    struct MotionModel
    {
        virtual ~MotionModel() = default;

        virtual float getPosVar() const = 0;
        virtual float getVelVar() const = 0;
        virtual float getAccVar() const = 0;
        virtual float getJerkVar() const = 0;

        virtual float getVelQ() const = 0;
        virtual float getAccQ() const = 0;
        virtual float getJerkQ() const = 0;

        virtual float getMemCov() const = 0;
    };

    class DynamicModel  : public MotionModel
    {
    public:
        float getPosVar() const override;
        float getVelVar() const override;
        float getAccVar() const override;
        float getJerkVar() const override;

        float getVelQ() const override;
        float getAccQ() const override;
        float getJerkQ() const override;

        float getMemCov() const override;

        Eigen::Vector<double, 8> getMotionDynamicsFactor () const;
        Eigen::Vector<double, 8> _motionDynamicsVector;
        void setMotionDynamicsFactor (Eigen::Vector<double, 8> v) { _motionDynamicsVector = std::move(v);} ;
        Eigen::Vector<double, 8> getMotionDynamicsFactorAuto () const{ return _motionDynamicsVector;};

    };

    struct Detector
    {
//        virtual const char* getDataset() const = 0;
        virtual float getGhostRemTh() const = 0;
        virtual float getConfTh() const = 0;
        virtual float getConfThConfirmed() const = 0;
    };

    struct Detector3D : public Detector {
        virtual ~Detector3D() = default;
        virtual float getEclTh() const = 0;
        virtual float getXVar() const = 0;
        virtual float getYVar() const = 0;
    };


    class Autoware : public Detector3D{
    public:
//        const char* getDataset() const override;
        float getEclTh() const override;
        float getGhostRemTh() const override;
        float getConfTh() const override;
        float getConfThConfirmed() const override;
        float getXVar() const override;
        float getYVar() const override;
    };


    inline thread_local std::unique_ptr<parameters::Detector3D> selectedDetector_3D = std::make_unique<Autoware>();
    inline thread_local std::unique_ptr<parameters::MotionModel> selectedMotionModel = std::make_unique<DynamicModel>();

}

#endif //CONFIG_H
