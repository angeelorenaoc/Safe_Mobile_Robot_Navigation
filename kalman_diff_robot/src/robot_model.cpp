#include "kalman_diff_robot/robot_model.hpp"

RobotModel::RobotModel()
{
    //------------------------------------------------------
    // Modelo dinámico discreto
    //------------------------------------------------------

    A_.setIdentity();

    A_(1,2) = 0.0018;

    A_(0,3) = 0.014998;
    A_(1,3) = -0.000004;
    A_(2,3) = -0.0000498;
    A_(3,3) = 0.999769;
    A_(4,3) = -0.0066265;


    A_(1,4) = 0.0012085;
    A_(2,4) = 0.0149379;
    A_(4,4) = 0.9917292;   


    B_.setZero();

    B_(0,0) = 0.000035;
    B_(1,0) = 0.000023;
    B_(2,0) = 0.0002843;
    B_(3,0) = 0.0046149;
    B_(4,0) = 0.0378548;
    
    B_(0,1) = 0.000035;
    B_(1,1) = -0.000023;
    B_(2,1) = -0.0002843;
    B_(3,1) = 0.0046149;
    B_(4,1) = -0.0378548;

    //------------------------------------------------------
    // Matriz de ruido del proceso
    //------------------------------------------------------

    Q_.setZero();

    Q_(0,0) = 1e-3;
    Q_(1,1) = 1e-3;
    Q_(2,2) = 1e-3;
    Q_(3,3) = 1e-2;
    Q_(4,4) = 1e-2;

    //------------------------------------------------------
    // Modelo encoder
    //------------------------------------------------------

    C_odom_.setZero();

    C_odom_(0,0) = 1.0;
    C_odom_(1,1) = 1.0;
    C_odom_(2,2) = 1.0;
    C_odom_(3,3) = 1.0;
    C_odom_(4,4) = 1.0;

    //------------------------------------------------------
    // Covarianza de los estados dados por el encoder
    //------------------------------------------------------

    R_odom_.setZero();

    R_odom_(0,0) = 5e-4;
    R_odom_(1,1) = 5e-4;
    R_odom_(2,2) = 5e-3;
    R_odom_(3,3) = 1e-4;
    R_odom_(4,4) = 5e-2;
}

const Eigen::Matrix<double,5,5>& RobotModel::getA() const
{
    return A_;
}

const Eigen::Matrix<double,5,2>& RobotModel::getB() const
{
    return B_;
}

const Eigen::Matrix<double,5,5>& RobotModel::getQ() const
{
    return Q_;
}

const Eigen::Matrix<double,5,5>& RobotModel::getOdomC() const
{
    return C_odom_;
}

const Eigen::Matrix<double,5,5>& RobotModel::getOdomR() const
{
    return R_odom_;
}
