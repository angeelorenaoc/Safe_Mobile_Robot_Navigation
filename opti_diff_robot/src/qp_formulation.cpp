#include "opti_diff_robot/qp_formulation.hpp"

QPSolution qp_cbf_clf(
    const Eigen::Vector2d&   tau_nom,
    const CLFConstraint*     clf_constraint,
    const CBFConstraint*     cbf_constraint,
    double                   tau_max,
    double h
)
{
    clock_t start = clock();

    const double p = 1.0;  // Slack delta

    OSQPInt n = 3;//variables: [tau1, tau2, delta]
    OSQPInt m = 5;//Restricciones

    // Funcion objetivo, parte cuadrática 
    OSQPFloat P_x[] = { 2.0, 2.0, 2.0 * p };
    OSQPInt   P_i[] = { 0,   1,   2 };
    OSQPInt   P_p[] = { 0,   1,   2,   3 };

    OSQPCscMatrix P;
    P.m    = n;
    P.n    = n;
    P.nzmax = 3;
    P.p    = P_p;
    P.i    = P_i;
    P.x    = P_x;
    P.nz   = -1;

    // Funcion objetivo, parte lineal
    OSQPFloat q_vec[] = {
        -2.0 * tau_nom(0),
        -2.0 * tau_nom(1),
         0.0
    };

    // ---------------------------------------------------
    // A — restricciones en formato CSC (column-major)
    //
    // Columna 0 (tau1):  filas 0,1,2        → Acbf(0), Aclf(0), 1
    // Columna 1 (tau2):  filas 0,1,3        → Acbf(1), Aclf(1), 1
    // Columna 2 (delta): filas 1,4          → -1, 1
    // ---------------------------------------------------
    OSQPFloat A_x[] = {
        // col 0
        cbf_constraint->Acbf(0),   // fila 0
        clf_constraint->Aclf(0),   // fila 1
        1.0,                        // fila 2 (box tau1)
        // col 1
        cbf_constraint->Acbf(1),   // fila 0
        clf_constraint->Aclf(1),   // fila 1
        1.0,                        // fila 3 (box tau2)
        // col 2
        -1.0,                       // fila 1 (slack CLF: Aclf·tau - delta <= bclf)
         1.0                        // fila 4 (delta >= 0)
    };

    OSQPInt A_i[] = {
        0, 1, 2,    // col 0
        0, 1, 3,    // col 1
        1, 4        // col 2
    };

    OSQPInt A_p[] = { 0, 3, 6, 8 };

    OSQPCscMatrix A;
    A.m     = m;
    A.n     = n;
    A.nzmax = 8;
    A.p     = A_p;
    A.i     = A_i;
    A.x     = A_x;
    A.nz    = -1;

    // ---------------------------------------------------
    // Límites l <= A·x <= u
    // Fila 0 CBF:    -inf <= ... <= bcbf
    // Fila 1 CLF:    -inf <= ... <= bclf
    // Fila 2 tau1:   -tau_max <= tau1 <= tau_max
    // Fila 3 tau2:   -tau_max <= tau2 <= tau_max
    // Fila 4 delta:  0 <= delta <= inf
    // ---------------------------------------------------
    OSQPFloat l_vec[] = {
        -OSQP_INFTY,
        -OSQP_INFTY,
        -tau_max,
        -tau_max,
         0.0
    };

    OSQPFloat u_vec[] = {
        cbf_constraint->bcbf,
        clf_constraint->bclf,
         tau_max,
         tau_max,
         OSQP_INFTY
    };

    // ---------------------------------------------------
    // Setup y resolución
    // ---------------------------------------------------
    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose = 0;

    OSQPSolver* solver = nullptr;
    osqp_setup(&solver, &P, q_vec, &A, l_vec, u_vec, m, n, &settings);
    osqp_solve(solver);

    QPSolution solution;

    //std::cout << "OSQP status: " << solver->info->status << std::endl;

    if (solver->info->status_val == OSQP_SOLVED)
    {
        solution.tau1   = solver->solution->x[0];
        solution.tau2   = solver->solution->x[1];
        solution.delta  = solver->solution->x[2];
        solution.solved = true;
    }
    else
    {
        /*std::cout
            << "[QP ERROR] Solver failed: "
            << solver->info->status
            << std::endl;*/

        if (h < 0.0)
        {
            solution.tau1 = -tau_max;
            solution.tau2 = -tau_max;
        }
        else
        {
            solution.tau1 =
                std::clamp(tau_nom(0), -tau_max, tau_max);

            solution.tau2 =
                std::clamp(tau_nom(1), -tau_max, tau_max);
        }

        solution.delta  = 0.0;
        solution.solved = false;
    }

    /*std::cout
        << "h = " << h
        << "  tau_fallback = ["
        << solution.tau1
        << ", "
        << solution.tau2
        << "]"
        << std::endl;*/

    clock_t end = clock();
    double time_ms = double(end - start) / CLOCKS_PER_SEC * 1000.0;
   // std::cout << "QP time: " << time_ms << " ms\n";

    osqp_cleanup(solver);
    return solution;
}