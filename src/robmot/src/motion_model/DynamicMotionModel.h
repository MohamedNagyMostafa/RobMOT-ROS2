//
// Created by mohamed-nagy on 05/06/24.
//

#ifndef TRACKING_3D_DYNAMICMOTIONMODEL_H
#define TRACKING_3D_DYNAMICMOTIONMODEL_H
#include <memory>
#include <cmath>
#include <numeric>
#include <iostream>
#include <vector>
#include <Eigen/Dense>


class DynamicMotionModel {

  private:
    class Node {
    public:
        Node(double value) : _value(value), _next(nullptr), _parent(nullptr), _idx(-1) {}

        double getValue() const { return _value; }

        void setNext(std::shared_ptr<Node> node) { _next = std::move(node); }

        void setParent(std::shared_ptr<Node> node) { _parent = std::move(node); }

        void setIndex(int idx) { _idx = idx; }

        int getIndex() const { return _idx; }

        std::shared_ptr<Node> getParent() const { return _parent; }

        std::shared_ptr<Node> getNext() const{ return _next; }

    private:
        int _idx;
        double _value;
        std::shared_ptr<Node> _next;
        std::shared_ptr<Node> _parent;
    };

    class WindowHolder {
    public:
        WindowHolder(){}
        WindowHolder(short size)
        {
            _maxSize    = size;
            _full       = false;
        }

        void print() const {
            auto currNode = _head.get();
            std::cout << "Seq: ";
            while (currNode) {
                std::cout << currNode->getValue() << " -> ";
                currNode = currNode->getNext().get();
            }
            std::cout << std::endl;
        }

        void addNode(double value) {
            auto node = std::make_shared<Node>(value);
            if (!_head) {
                node->setIndex(0);
                _head = node;
                _tail = _head;
                return;
            }

            if (_maxSize && !_full) {
                node->setIndex(_tail->getIndex() + 1);
                node->setParent(_tail);
                _tail->setNext(std::move(node));
                _tail = _tail->getNext();
                if (!(_tail->getIndex() + 1 < _maxSize)) {
                    _full = true;
                }
                return;
            }

            _head = std::move(_head->getNext());
            node->setParent(_tail);
            _tail->setNext(std::move(node));
            _tail = _tail->getNext();
        }

        void reset() {
            _head.reset();
            _tail = nullptr;
            _full = false;
        }

        double getDeviation() const {
            if (!_head) return 0;

            std::vector<double> measurements;
            auto currNode = _head.get();
            while (currNode) {
                measurements.push_back(currNode->getValue());
                currNode = currNode->getNext().get();
            }
            if(measurements.size() < 2) return 0;
            double sum = std::accumulate(measurements.begin(), measurements.end(), 0.0);

            double mean = sum / measurements.size();
            double squaredSum = 0.0;

            for (double value : measurements) {
                squaredSum += std::pow(value - mean, 2);
            }

            return std::sqrt(squaredSum / float(measurements.size()-1));
        }

        double getValueFromLastAtIndex(int idx) const {
            auto currNode = _tail;
            while (currNode && idx-- > 0) {
                currNode = currNode->getParent();
            }

            if (currNode) {
                return currNode->getValue();
            }

            return NULL_;
        }

        ~WindowHolder() {
            reset();
        }

        static constexpr double NULL_ = -1000;

    private:
        std::shared_ptr<Node> _head;
        std::shared_ptr<Node> _tail;
        bool _full;
        int _maxSize;
    };


    Eigen::Vector<double, 8> _motionDynamicsVector;
    Eigen::Vector<double, 8> _motionDynamicsState;
    Eigen::Vector<double, 8> _motionDynamicsFactor;

    WindowHolder _windowHolderAccY;
    WindowHolder _windowHolderVelY;
    WindowHolder _windowHolderPosY;

    WindowHolder _windowHolderAccX;
    WindowHolder _windowHolderVelX;
    WindowHolder _windowHolderPosX;

public:
    DynamicMotionModel();
    void printSTD() const;
    double addNewUpdatedMeasurement(Eigen::Vector2d measurement);
    void motionDynamicsUpdate();
    Eigen::Vector<double, 8> motionDynamicsAdjustment();
    void motionStateUpdate(Eigen::Vector<double, 8>& motionDynamicsAdjVector);
    Eigen::Vector<double, 8> getMotionDynamicsState() const { return _motionDynamicsState;}
    Eigen::Vector<double, 8> getMotionDynamicsVector() const;

};


#endif //TRACKING_3D_DYNAMICMOTIONMODEL_H
