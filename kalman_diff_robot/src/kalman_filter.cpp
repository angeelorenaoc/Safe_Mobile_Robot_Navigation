#include "kalman_diff_robot/kalman_filter.hpp"

#include <stdexcept>
#include <cmath>
KalmanFilter::KalmanFilter()
{
}

void KalmanFilter::initialize(
    const Eigen::MatrixXd& A,
    const Eigen::MatrixXd& B,
    const Eigen::MatrixXd& Q)
{
    A_ = A;
    B_ = B;
    Q_ = Q;
}

void KalmanFilter::setState(
    const Eigen::VectorXd& x0)
{
    x_ = x0;
}

void KalmanFilter::setCovariance(
    const Eigen::MatrixXd& P0)
{
    P_ = P0;
}

void KalmanFilter::predict(
    const Eigen::VectorXd& u)
{
    if (x_.size() == 0)
    {
        throw std::runtime_error("KalmanFilter: el estado no ha sido inicializado.");
    }

    x_ = A_ * x_ + B_ * u;

    P_ = A_ * P_ * A_.transpose() + Q_;
}

void KalmanFilter::update(
    const Eigen::VectorXd& z,
    const Eigen::MatrixXd& C,
    const Eigen::MatrixXd& R)
{
    if (z.rows() != C.rows())
    {
        throw std::runtime_error("KalmanFilter: dimensiones incompatibles entre z y C.");
    }

    // Innovación
    Eigen::VectorXd y = z - C * x_;

    // Covarianza de la innovación
    Eigen::MatrixXd S = C * P_ * C.transpose() + R;

    // Ganancia de Kalman
    Eigen::MatrixXd K = P_ * C.transpose() * S.inverse();

    // Actualización del estado
    x_ = x_ + K * y;

    // Matriz identidad
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(
        P_.rows(),
        P_.cols());

    // Actualización de la covarianza (Forma de Joseph)
    P_ =
        (I - K * C) *
        P_ *
        (I - K * C).transpose()
        +
        K * R * K.transpose();
}

Eigen::VectorXd KalmanFilter::getState() const
{
    return x_;
}

Eigen::MatrixXd KalmanFilter::getCovariance() const
{
    return P_;
}