#pragma once

#include <Eigen/Dense>
#include <ctime>
#include <iostream>
#include "opti_diff_robot/cbf_clf.hpp"

extern "C"
{
#include <osqp/osqp.h>
}

struct QPSolution
{
    double tau1;
    double tau2;
    double delta;
    bool solved;
};

// CORRECCIÓN: tau_max se pasa como argumento, no hardcodeado
QPSolution qp_cbf_clf(
    const Eigen::Vector2d&   tau_nom,
    const CLFConstraint*     clf_constraint,
    const CBFConstraint*     cbf_constraint,
    double                   tau_max,
    double h
);