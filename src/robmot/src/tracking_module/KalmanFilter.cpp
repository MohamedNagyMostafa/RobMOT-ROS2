//
// Created by nagy on ٣٠‏/٩‏/٢٠٢٣.
//

#include "KalmanFilter.h"
#include "../util.cpp"

Eigen::MatrixXd KalmanFilter::F() const {
    Eigen::Matrix<double, 8, 8> f;
    double t      = _dt;
    double&& t_2    = pow(_dt, 2) / 2.;
    double&& t_3    = pow(_dt, 3) /6.;

    f << 1, 0, t, 0, t_2,   0,t_3,   0,
         0, 1, 0, t,   0, t_2,  0, t_3,
         0, 0, 1, 0,   t,   0,t_2,   0,
         0, 0, 0, 1,   0,   t,  0, t_2,
         0, 0, 0, 0,   1,   0,  t,   0,
         0, 0, 0, 0,   0,   1,  0,   t,
         0, 0, 0, 0,   0,   0,  1,   0,
         0, 0, 0, 0,   0,   0,  0,   1;
    return std::move(f);
}

Eigen::MatrixXd KalmanFilter::Q() const {
    Eigen::Matrix<double, 8, 8> q;

    double&& delta_k1 = 1/20. * pow(_dt, 5) * _qa  + 1/252. * pow(_dt, 7) * _qj  + 1/3. * pow(_dt, 3) * _qv;
    double&& delta_k2 = 1/8.  * pow(_dt, 4) * _qa  + 1/72.  * pow(_dt, 6) * _qj  + 1/2. * pow(_dt, 2) * _qv;
    double&& delta_k3 = 1/6.  * pow(_dt, 3) * _qa  + 1/30.  * pow(_dt, 5) * _qj;
    double&& delta_k4 =                                    1/24.  * pow(_dt, 4) * _qj;
    double&& delta_k5 = 1/3.  * pow(_dt, 3) * _qa  + 1/20.  * pow(_dt, 5) * _qj  + _dt * _qv;
    double&& delta_k6 = 1/2.  * pow(_dt, 2) * _qa  + 1/8.   * pow(_dt, 4) * _qj;
    double&& delta_k7 =                                    1/6.   * pow(_dt, 3) * _qj;
    double&& delta_k8 = _dt * _qa                        + 1/3.   * pow(_dt, 3) * _qj;
    double&& delta_k9 =                                    1/2.   * pow(_dt, 2) * _qj;
    double&& delta_k10 =                                                          _dt * _qj;

    q <<
            delta_k1,        0, delta_k2,        0, delta_k3,        0, delta_k4,        0,
                   0, delta_k1,        0, delta_k2,        0, delta_k3,        0, delta_k4,
            delta_k2,        0, delta_k5,        0, delta_k6,        0, delta_k7,        0,
                   0, delta_k2,        0, delta_k5,        0, delta_k6,        0, delta_k7,
            delta_k3,        0, delta_k6,        0, delta_k8,        0, delta_k9,        0,
                   0, delta_k3,        0, delta_k6,        0, delta_k8,        0, delta_k9,
            delta_k4,        0, delta_k7,        0, delta_k9,        0, delta_k10,       0,
                   0, delta_k4,        0, delta_k7,        0, delta_k9,         0, delta_k10;


    return std::move(q);
}

Eigen::MatrixXd KalmanFilter::H() const {
    Eigen::Matrix<double, 2, 8> h;

    h <<    1, 0, 0, 0, 0, 0, 0, 0,
            0, 1, 0, 0, 0, 0, 0, 0;

    return std::move(h);
}

void KalmanFilter::prediction(Eigen::VectorXd& x, Eigen::Matrix<double, 8, 8>& P, const Object* object) {
    // std::cout <<"F: "<< F() << std::endl;
    // std::cout <<"Q: "<< Q() << std::endl;
    if(dynamic_cast<parameters::DynamicModel*>(parameters::selectedMotionModel.get()))
    {
        // if (object->trackId == 0) {
        // object->dynamicMotionModel.printSTD();
        // std::cout <<" Current State" << std::endl;
        // std::cout << object->dynamicMotionModel.getMotionDynamicsState()<< std::endl;
        // std::cout <<"Object Motion" <<std::endl;
        // std::cout << object->dynamicMotionModel.getMotionDynamicsVector()<< std::endl;

         // }

        x   =  F() * x.cwiseProduct(object->dynamicMotionModel.getMotionDynamicsState()); // F_6x6 x_6,1
        // std::cout<<"passed"<<std::endl;
    }
    else
    {

        x   =  F() * x; // F_6x6 x_6,1

    }
    P   = F() * P * F().transpose() + Q(); // F_6x6, P_6x6, Q_6x6
}

void KalmanFilter::update(Eigen::VectorXd & x, Eigen::Matrix<double, 8, 8>& P, const Eigen::Vector2d & z, long& trackId, int& streamId, double& altZ, Object* object) {

    Eigen::VectorXd&& residual                  = z -  H() *  x; // z_2x1 H_2x6  x_6x1

    // std::cout<< "residual : \n" << residual<<std::endl;

    Eigen::Matrix<double, 2, 2>&& co_residual   = H() * P * H().transpose() + _r; // H_2x6 P_6x6 (H^T)_6x2 R_2x2
    //     std::cout<< "co-residual : \n" << co_residual.inverse()<<std::endl;

    Eigen::Matrix<double, 8, 2>&& K             = P * H().transpose() * co_residual.inverse(); // P_6x6 * (H^T)_6x2 co_r_2x2
    //    std::cout<< "H-transpose : \n" << H().transpose()<<std::endl;
    //    std::cout<< "P-covar : \n" << P<<std::endl;

    // std::cout<< "K: \n" << K<<std::endl;
    x   = x +  K * residual; // x_6x1 K_6x2 re_2x1
    //x.segment(2,6) = (x.segment(2,6).array() * 10).floor() / 10.;

    // Rounding x.
    //    x.segment(2,6) = (x.segment(2,6).array() * 10).floor() / 10.;
    Eigen::MatrixXd identityMatrix = Eigen::MatrixXd::Identity(2, 2);

    Eigen::Vector2d postZ = z -  (H() * K) * (_r.diagonal()); // H:2x8 , K: 8x2  I: 2x2 _r: 2x2

    //   std::cout <<" pased"<<std::endl;
    P   = (Eigen::MatrixXd::Identity(x.size(), x.size()) - K * H()) * P; // K_6x2 H_2x6
    if(dynamic_cast<parameters::DynamicModel*>(parameters::selectedMotionModel.get()))
    {
        std::cout<<"KF object "<< object->trackId << " z is " << z.transpose() << " post z is " << postZ.transpose() << std::endl;
        std::cout<< "previous motion dynamic state -> " << object->dynamicMotionModel.getMotionDynamicsState().transpose()<<std::endl;
        // std::cout <<" No dynamic" << std::endl;
        // std::cout << "Type of selectedMotionModel: " << typeid(*parameters::selectedMotionModel).name() << std::endl;
        // if (object->trackId == 3) {
        //     std::cout<<"current mesurement: " << z << " post measurement: " << postZ << std::endl;
        // }
        auto v= object->dynamicMotionModel.addNewUpdatedMeasurement(postZ);
        object->dynamicMotionModel.motionDynamicsUpdate();
        auto adjustedMotionDynamics = object->dynamicMotionModel.motionDynamicsAdjustment();
        std::cout<< " motion dynamic adjusted -> " <<adjustedMotionDynamics.transpose()<<std::endl;

        object->dynamicMotionModel.motionStateUpdate(adjustedMotionDynamics);
        std::cout<< " motion state updated -> " << object->dynamicMotionModel.getMotionDynamicsState().transpose()<<std::endl;

        // if(object->trackId == 0)
        //     Helper::recordObjectsDynamicStateUpdate(streamId, object->dynamicMotionModel.getMotionDynamicsState());

        // if (object->trackId == 3) {
        //     std::cout<<" Next state estimation for car 3 is :" << object->_3dBoxLiDAR->stateEstimation(0) << " " <<object->_3dBoxLiDAR->stateEstimation(1) << " " <<object->_3dBoxLiDAR->location(2)<<std::endl;
        //     std::cout << " ---- > "<<object->dynamicMotionModel.getMotionDynamicsState()<<std::endl;
        //     std::cout << " ---- > "<<object->dynamicMotionModel.getMotionDynamicsVector()<<std::endl;
        // }
    }


}
