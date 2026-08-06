#pragma once
#include <Eigen/Dense>

class KalmanFilter
{
public:

    KalmanFilter();

    void initialize(
        const Eigen::MatrixXd& A,
        const Eigen::MatrixXd& B,
        const Eigen::MatrixXd& Q);

    void setState(
        const Eigen::VectorXd& x0);

    void setCovariance(
        const Eigen::MatrixXd& P0);

    void predict(
        const Eigen::VectorXd& u);

    void update(
        const Eigen::VectorXd& z,
        const Eigen::MatrixXd& C,
        const Eigen::MatrixXd& R);

    Eigen::VectorXd getState() const;

    Eigen::MatrixXd getCovariance() const;

private:

    Eigen::MatrixXd A_;

    Eigen::MatrixXd B_;

    Eigen::MatrixXd Q_;

    Eigen::MatrixXd P_;

    Eigen::VectorXd x_;

};
