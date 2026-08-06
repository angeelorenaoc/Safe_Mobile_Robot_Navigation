#include "opti_diff_robot/dynamics.hpp"

void model_init(DynamicsModel* model)
{
    model->M.setZero();
    model->Mb.setZero();
    model->Mb_inv.setZero();

    model->Vm.setZero();
    model->Vm_b.setZero();

    model->B.setZero();
    model->B_b.setZero();

    model->S.setZero();
    model->S_prev.setZero();

    model->F_b.setZero(); 
    model->Beta = 5.0e-4; 

    model->q.setZero();
    model->q_prev.setZero();
    model->q_dot.setZero();

    model->tau.setZero();

    model->etha.setZero();
    model->etha_dot.setZero();
    model->etha_ref.setZero();

    model->D_dot = 0.0;
}

void Estimate_B(DynamicsModel* model)
{
    double theta = model->q(2);

    double d = model->distance;
    double gamma = model->gamma;
    double R = model->R;
    double r = model->r;

    model->B <<

        (1/r)*cos(theta),
        (1/r)*cos(theta),

        (1/r)*sin(theta),
        (1/r)*sin(theta),

        (1/r)*(R - d*sin(gamma)),
        (1/r)*(-R - d*sin(gamma));

}

void Estimate_Bb(DynamicsModel* model)
{
    Estimate_S(model);
    Estimate_B(model);

    model->B_b =
        model->S.transpose() * model->B;
}

void Estimate_F_b(DynamicsModel* model)
{
    model->F_b <<

        model->Beta,
        0,

        0,
        model->Beta;        
}

void Estimate_M(DynamicsModel* model)
{
    double theta = model->q(2);

    double m = model->mass;
    double d = model->distance;
    double gamma = model->gamma;

    model->M <<

        m,
        0.0,
        -m*d*sin(theta + gamma),

        0.0,
        m,
        m*d*cos(theta + gamma),

        -m*d*sin(theta + gamma),
        m*d*cos(theta + gamma),
        m*d*d + model->inertia;
}

void Estimate_Mb(DynamicsModel* model)
{
    Estimate_S(model);

    Estimate_M(model);

    model->Mb =
        model->S.transpose() *
        (model->M * model->S);
}

void Estimate_inverse_Mb(DynamicsModel* model)
{
    model->Mb_inv =
        model->Mb.ldlt().solve(
            Eigen::Matrix2d::Identity()
        );
}

void Estimate_S(DynamicsModel* model)
{
    double theta = model->q(2);

    model->S <<

        cos(theta),
        -model->distance*sin(theta + model->gamma),

        sin(theta),
        model->distance*cos(theta + model->gamma),

        0.0,
        1.0;
}

void Estimate_Vm_b(DynamicsModel* model)
{
    auto S_current = ComputeS(model->q, model);
    model->S = S_current;
    model->S_prev = ComputeS(model->q_prev, model);
    Estimate_M(model);

    Eigen::Matrix<double,3,2> S_dot =
        (S_current - model->S_prev)/model->Ts;

    double theta_dot =
        (model->q(2)-model->q_prev(2))
        /model->Ts;

    model->Vm = Eigen::Matrix3d::Zero();

    model->Vm(0,1) =
    -model->mass*
     model->distance*
     sin(model->q(2)+model->gamma)*
     theta_dot;

    model->Vm(1,1) =
     model->mass*
     model->distance*
     cos(model->q(2)+model->gamma)*
     theta_dot; //Revisar este termino

    model->Vm_b =
        S_current.transpose()*
        (model->M*S_dot)
        +
        S_current.transpose()*
        (model->Vm*S_current);
}

Eigen::Vector2d ComputeEthaRef(DynamicsModel* model){
    return
        model->S
        .completeOrthogonalDecomposition()
        .solve(model->q_dot);
}

void UpdateQDot(DynamicsModel* model)
{
    model->q_dot = model->S * model->etha;
}

Eigen::Matrix<double,3,2> ComputeS(const Eigen::Vector3d& q, DynamicsModel* model)
{
    Eigen::Matrix<double,3,2> S;

    double theta = q(2);

    S <<
        cos(theta),
        -model->distance*sin(theta + model->gamma),

        sin(theta),
        model->distance*cos(theta + model->gamma),

        0.0,
        1.0;

    return S;
}