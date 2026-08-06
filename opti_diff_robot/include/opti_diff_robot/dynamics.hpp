#pragma once

#include <Eigen/Dense>
#include <cmath>

struct DynamicsModel
{
    // Matrices
    Eigen::Matrix3d M;
    Eigen::Matrix2d Mb;
    Eigen::Matrix2d Mb_inv;

    Eigen::Matrix3d Vm;
    Eigen::Matrix2d Vm_b;

    Eigen::Matrix2d F_b; //Matriz de fuerzas disipativas

    Eigen::Matrix<double,3,2> B;
    Eigen::Matrix2d B_b;

    Eigen::Matrix<double,3,2> S;
    Eigen::Matrix<double,3,2> S_prev;

    // Estados
    Eigen::Vector3d q;
    Eigen::Vector3d q_prev;
    Eigen::Vector3d q_dot;

    Eigen::Vector2d tau;
    Eigen::Vector2d etha;
    Eigen::Vector2d etha_dot;
    Eigen::Vector2d etha_ref;

    // Parámetros
    double mass;
    double distance;
    double gamma;
    double inertia;
    double r;
    double R;
    double Ts;
    double Beta;

    // Control
    double kx;
    double ky;
    double ktheta;
    double kv;
    double kw;

    double D_dot;
};

struct StateObjective
{
    Eigen::Vector2d position;
    double velocity;
    double distance_objective;
};

void model_init(DynamicsModel* model);
void Estimate_S(DynamicsModel* model);
void Estimate_M(DynamicsModel* model);
void Estimate_B(DynamicsModel* model);
void Estimate_Mb(DynamicsModel* model);
void Estimate_inverse_Mb(DynamicsModel* model);
void Estimate_Bb(DynamicsModel* model);
void Estimate_Vm_b(DynamicsModel* model);
void Estimate_F_b(DynamicsModel* model);
Eigen::Vector2d ComputeEthaRef(DynamicsModel* model);
void UpdateQDot(DynamicsModel* model);
Eigen::Matrix<double,3,2> ComputeS(const Eigen::Vector3d& q,DynamicsModel* model);