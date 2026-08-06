#pragma once

#include "opti_diff_robot/dynamics.hpp"
#include <Eigen/Dense>

struct CLFConstraint
{
    Eigen::RowVector2d Aclf;
    double bclf;
};

struct CBFConstraint
{
    Eigen::RowVector2d Acbf;
    double bcbf;
};

CBFConstraint ComputeCBF(
    DynamicsModel* model,
    double D,
    double tf,
    double v_obj,
    double dmin,
    double alpha,
    double v_robot
);

CLFConstraint ComputeCLF(
    DynamicsModel* model,
    double v_obj,
    double phi,
    double dot_v_obj,
    double v_robot
);