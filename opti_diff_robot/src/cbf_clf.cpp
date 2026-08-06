#include "opti_diff_robot/cbf_clf.hpp"
//#include "opti_diff_robot/dynamics.hpp"

CBFConstraint ComputeCBF(
    DynamicsModel* model,
    double D,
    double tf,
    double v_obj,
    double dmin,
    double alpha, 
    double v_robot
)
{
    CBFConstraint cbf;

   // double h = D - dmin - tf * model->etha(0);
   double h = D - dmin - tf * v_robot;

    Eigen::RowVector2d e1;
    e1 << 1.0, 0.0;

    auto Mb_solver = model->Mb.ldlt();

    cbf.Acbf = e1 * Mb_solver.solve(model->B_b);

    
    Eigen::Vector2d dyn_term =
        Mb_solver.solve(model->Vm_b * -1 * model->etha - model->F_b * model->etha);

    cbf.bcbf =
        (1.0 / tf) *
        (model->etha(0) - v_obj + alpha * h)
        + e1 * dyn_term;

    return cbf;
}

CLFConstraint ComputeCLF(
    DynamicsModel* model,
    double v_obj,
    double phi,
    double dot_v_obj, 
    double v_robot
)
{
    CLFConstraint clf;

    //double l = model->etha(0) - v_obj;
    double l = v_robot - v_obj;

    Eigen::RowVector2d e1;
    e1 << 1.0, 0.0;

    auto Mb_solver = model->Mb.ldlt();

    Eigen::RowVector2d common_term =
        e1 * Mb_solver.solve(model->B_b);

    clf.Aclf = 2.0 * l * common_term;

    Eigen::Vector2d dyn_term =
        Mb_solver.solve(model->Vm_b * -1 * model->etha - model->F_b * model->etha); 


    double dyn_scalar = (e1 * dyn_term)(0,0);

    clf.bclf =
        2.0 * l * dot_v_obj
        - phi * l * l
        + 2.0 * l * dyn_scalar;

    return clf;
}