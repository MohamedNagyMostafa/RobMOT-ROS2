//
// Created by nagy on ٣٠‏/٩‏/٢٠٢٣.
//

#ifndef TRACKING_3D_KALMANFILTER_H
#define TRACKING_3D_KALMANFILTER_H
#include "../datatype/data_structure.cpp"


class KalmanFilter {
public:
    KalmanFilter(const float& qa, const float& qv, const float& qj, double& dt, Eigen::Matrix<double,2, 2>& r):_qa(qa), _qv(qv), _qj(qj),_dt(dt), _r(r){}; // TODO: dt should be computed based on the frequency.
    ~KalmanFilter() = default;


    void prediction(Eigen::VectorXd& x, Eigen::Matrix<double, 8, 8>& P, const Object* object); // State, Covariance
    void update(Eigen::VectorXd & x, Eigen::Matrix<double, 8, 8>& P, const Eigen::Vector2d & z, long& trackId, int& streamId, double& altZ, Object* object); // state, covariance, measurement, noise.
    void set_dt(double& dt){_dt= dt;};
private:
    double& _dt;
    const float& _qa, _qv, _qj;
    const Eigen::Matrix<double, 2, 2>& _r;

    Eigen::MatrixXd F() const;
    Eigen::MatrixXd Q() const;
    Eigen::MatrixXd H() const;
};


#endif //TRACKING_3D_KALMANFILTER_H
