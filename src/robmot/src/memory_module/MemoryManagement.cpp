//
// Created by nagy on ٢٩‏/٣‏/٢٠٢٢.
//

#include "MemoryManagement.h"

#include <utility>
#include "../util.cpp"
#include "../config/config.h"
MemoryManagement::MemoryManagement(bool bVisual)
{
    visual = bVisual;
    nextId = 0;
}

void MemoryManagement::updateAssociatedObjects(const std::map<int, int> &matches,  std::vector<std::unique_ptr<Object>>&currentObservation, int streamId, bool appearanceActivated)
{


    if(shortTermMemory.empty())
    {
        for(auto& object : currentObservation)
        {
            object->trackId = nextId;
            nextId++;
            object->validationScore = 0;
            object->_3dBoxLiDAR->intervalTime = 0;
            if (object->_3dBoxLiDAR)
                object->_3dBoxLiDAR->lastObservation = streamId;
            if (object->_2dBoxCam) {
                object->_2dBoxCam->lastObservation = streamId;
            }

            shortTermMemory.emplace_back(std::move(object));
        }
    }
    else
    {

        /// 2D tracking by appearance only if found
        /// 3D tracking by trajectory only if found
        /// Case 1: Found on LiDAR only and associated
        ///     LiDAR -> found, 2D data as its but found false, transfer 3D data into
        /// Case 2: Found on Camera only and associated
        /// CAse 3: Found on LiDAR and Camera, associated by both
        // Case 1: First frame, no saved objects.

        // Case 2: Association matched objects
        for(auto match: matches)
        {

            // Current observation
            auto& currentObject   = currentObservation.at(match.first);

            // Previous Observation
            auto& previousObject  = shortTermMemory.at(match.second);

            // Copy previous track id & KF estimation
            currentObject->trackId = (*previousObject).trackId;


            if(currentObject->_3dBoxLiDAR) // Case: LiDAR is found
            {
                // Case A.1: Previous observation with LiDAR
                if((*previousObject)._3dBoxLiDAR) // LiDAR was there before
                {
                    currentObject->_3dBoxLiDAR->stateEstimation = (*previousObject)._3dBoxLiDAR->stateEstimation;
                    currentObject->setCovariance(std::move((*previousObject).getCovariance()));

                    currentObject->_3dBoxLiDAR->observationNumber += (*previousObject)._3dBoxLiDAR->observationNumber;
                    // std::cout<<"object "<< (*previousObject).trackId <<" last observation is " << (*previousObject)._3dBoxLiDAR->lastObservation<<std::endl;
                    // For confidence
                    currentObject->_3dBoxLiDAR->intervalTime     = streamId - previousObject->_3dBoxLiDAR->lastObservation - 1 ;

                    currentObject->dynamicMotionModel = previousObject->dynamicMotionModel;

                }
                currentObject->_3dBoxLiDAR->found = true; // unnecessary
                currentObject->_3dBoxLiDAR->lastObservation = streamId;

            }
            else
            { // Case A.3: No recent LiDAr, means matched by cam if previous LiDAR is found.
                if((*previousObject)._3dBoxLiDAR)
                {
                    currentObject->_3dBoxLiDAR = previousObject->_3dBoxLiDAR;
                    currentObject->dynamicMotionModel = previousObject->dynamicMotionModel;
                    currentObject->_3dBoxLiDAR->found = false;

                }

            }
            currentObject->validationScore =  previousObject->validationScore;
            currentObject->isConfirmed      = previousObject->isConfirmed;

            if (currentObject->_2dBoxCam) {
                if((*previousObject)._2dBoxCam) {

                    currentObject->_2dBoxCam->observationNumber += (*previousObject)._2dBoxCam->observationNumber;
                    // For confidence
                    currentObject->_2dBoxCam->intervalTime     = streamId - previousObject->_2dBoxCam->lastObservation - 1;

                }
                currentObject->_2dBoxCam->found = true; // unnecessary
                currentObject->_2dBoxCam->lastObservation = streamId;
            }
            else {
                if((*previousObject)._2dBoxCam)
                {
                    currentObject->_2dBoxCam = previousObject->_2dBoxCam;
                    currentObject->_2dBoxCam->found = false;
                }
            }

            // Copy setting information
            shortTermMemory.at(match.second) = std::move(currentObject);
        }

        // Add objects that doesn't match any
        for(int index = 0; index < currentObservation.size(); index++)
        {
            // To skip associated objects
            bool accept = true;
            if(!matches.empty())
            {
                for(auto match: matches) if (index == match.first){ accept = false; break;}
                if(!accept) continue;
            }
            // Get object information
            auto& object = currentObservation.at(index);

            if (object->_3dBoxLiDAR) {
                object->_3dBoxLiDAR->lastObservation = streamId;
                object->_3dBoxLiDAR->intervalTime = 0;
                object->_3dBoxLiDAR->found = true;

            }

            if (object->_2dBoxCam) {
                object->_2dBoxCam->lastObservation = streamId;
                object->_2dBoxCam->intervalTime = 0;
                object->_2dBoxCam->found = true;
            }

            object->validationScore = 0;
            // Setup tracking id.
            object->trackId = nextId;
            nextId++;
            // Add to memory.
            shortTermMemory.emplace_back(object.release());

        }
    }

}

void MemoryManagement::updateObjectStatus(int& streamId, std::vector<int>& confirmedObjects)
{
    // std::cout<<"starting updating"<<std::endl;
    for(int i =0; i < shortTermMemory.size(); i++)
    {
        // std::cout<<"object "<< i <<std::endl;

        auto& object = shortTermMemory.at(i);
        Helper::trajectoryValidationUpdate(*object);
        // std::cout<<"update validation"<<std::endl;
        if(!object->isConfirmed &&  (object->validationScore > selectedDetector_3D->getGhostRemTh()))// || object->confidenceScore > parameters::Casc::confirmTh)
        {
            // std::cout << "Object confiremd "<< object->trackId << " score: "<< object->validationScore << std::endl;
            object->isConfirmed = true;
            confirmedObjects.push_back(object->trackId);
        }
//        std::cout<<"object: " << object->trackId << " of covariance "<< object->getCovariance()(0, 0)  <<", "<<object->getCovariance()(1, 1) <<std::endl;
        if(object->_3dBoxLiDAR && (object->getCovariance()(0, 0) > parameters::selectedMotionModel->getMemCov() || object->getCovariance()(1, 1) > parameters::selectedMotionModel->getMemCov())) //|| ((!object->_3dBoxLiDAR || object->_3dBoxLiDAR->isFlipped()) && object->_2dBox->isFlipped()))
    {

            shortTermMemory.erase(shortTermMemory.begin() + i);
            i--;
            continue;
    }


    }
}

std::vector<std::unique_ptr<Object>>& MemoryManagement::getSavedObjects()
{
    return shortTermMemory;
}
