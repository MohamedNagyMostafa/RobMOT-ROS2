//
// Created by nagy on ٢٩‏/٣‏/٢٠٢٢.
//

#ifndef TRACKING_3D_MEMORYMANAGEMENT_H
#define TRACKING_3D_MEMORYMANAGEMENT_H

#include <iostream>
#include <random>

#include "../datatype/data_structure.cpp"


class MemoryManagement{

private:
    std::vector<std::unique_ptr<Object>> shortTermMemory;
    std::vector<Object*> longTermMemory;
    int nextId;
    bool visited[100];
    bool visual;

public:
    MemoryManagement(bool bVisual = false);

     std::vector<std::unique_ptr<Object>>& getSavedObjects() ;
    void updateAssociatedObjects(const std::map<int, int>& matches,  std::vector<std::unique_ptr<Object>>& currentObservation, int streamId, bool appearanceActivated);
    long pickUniqueId();
    void updateObjectStatus(int& streamId, std::vector<int>&);

};


#endif //TRACKING_3D_MEMORYMANAGEMENT_H
