/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * Licensed under the 2-Clause BSD License.
 */

#ifndef ACADOS_SOLVER_MPC_H_
#define ACADOS_SOLVER_MPC_H_

#include "acados/utils/types.h"

#include "acados_c/ocp_nlp_interface.h"
#include "acados_c/external_function_interface.h"

#define MPC_NX     4
#define MPC_NZ     0
#define MPC_NU     2
#define MPC_NP     0
#define MPC_NP_GLOBAL     0
#define MPC_NBX    4
#define MPC_NBX0   4
#define MPC_NBU    2
#define MPC_NSBX   4
#define MPC_NSBU   0
#define MPC_NSH    0
#define MPC_NSH0   0
#define MPC_NSG    0
#define MPC_NSPHI  0
#define MPC_NSHN   0
#define MPC_NSGN   0
#define MPC_NSPHIN 0
#define MPC_NSPHI0 0
#define MPC_NSBXN  4
#define MPC_NS     4
#define MPC_NS0    0
#define MPC_NSN    4
#define MPC_NG     0
#define MPC_NBXN   4
#define MPC_NGN    0
#define MPC_NY0    4
#define MPC_NY     4
#define MPC_NYN    4
#define MPC_N      10
#define MPC_NH     0
#define MPC_NHN    0
#define MPC_NH0    0
#define MPC_NPHI0  0
#define MPC_NPHI   0
#define MPC_NPHIN  0
#define MPC_NR     0

#ifdef __cplusplus
extern "C" {
#endif


// ** capsule for solver data **
typedef struct MPC_solver_capsule
{
    // acados objects
    ocp_nlp_in *nlp_in;
    ocp_nlp_out *nlp_out;
    ocp_nlp_out *sens_out;
    ocp_nlp_solver *nlp_solver;
    void *nlp_opts;
    ocp_nlp_plan_t *nlp_solver_plan;
    ocp_nlp_config *nlp_config;
    ocp_nlp_dims *nlp_dims;

    // number of expected runtime parameters
    unsigned int nlp_np;

    /* external functions */

    // dynamics

    external_function_external_param_casadi *discr_dyn_phi_fun;
    external_function_external_param_casadi *discr_dyn_phi_fun_jac_ut_xt;





    // cost






    // constraints







} MPC_solver_capsule;

ACADOS_SYMBOL_EXPORT MPC_solver_capsule * MPC_acados_create_capsule(void);
ACADOS_SYMBOL_EXPORT int MPC_acados_free_capsule(MPC_solver_capsule *capsule);

ACADOS_SYMBOL_EXPORT int MPC_acados_create(MPC_solver_capsule * capsule);

ACADOS_SYMBOL_EXPORT int MPC_acados_reset(MPC_solver_capsule* capsule, int reset_qp_solver_mem, int reset_numerical_values, int reset_solver_options, int reset_x_to_x0_bar);

/**
 * Generic version of MPC_acados_create which allows to use a different number of shooting intervals than
 * the number used for code generation. If new_time_steps=NULL and n_time_steps matches the number used for code
 * generation, the time-steps from code generation is used.
 */
ACADOS_SYMBOL_EXPORT int MPC_acados_create_with_discretization(MPC_solver_capsule * capsule, int n_time_steps, double* new_time_steps);
/**
 * Update the time step vector. Number N must be identical to the currently set number of shooting nodes in the
 * nlp_solver_plan. Returns 0 if no error occurred and a otherwise a value other than 0.
 */
ACADOS_SYMBOL_EXPORT int MPC_acados_update_time_steps(MPC_solver_capsule * capsule, int N, double* new_time_steps);
/**
 * This function is used for updating an already initialized solver with a different number of qp_cond_N.
 */
ACADOS_SYMBOL_EXPORT int MPC_acados_update_qp_solver_cond_N(MPC_solver_capsule * capsule, int qp_solver_cond_N);
ACADOS_SYMBOL_EXPORT int MPC_acados_update_params(MPC_solver_capsule * capsule, int stage, double *value, int np);
ACADOS_SYMBOL_EXPORT int MPC_acados_update_params_sparse(MPC_solver_capsule * capsule, int stage, int *idx, double *p, int n_update);
ACADOS_SYMBOL_EXPORT int MPC_acados_set_p_global_and_precompute_dependencies(MPC_solver_capsule* capsule, double* data, int data_len);

ACADOS_SYMBOL_EXPORT int MPC_acados_solve(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int MPC_acados_setup_qp_matrices_and_factorize(MPC_solver_capsule* capsule);



ACADOS_SYMBOL_EXPORT int MPC_acados_free(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void MPC_acados_print_stats(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT int MPC_acados_custom_update(MPC_solver_capsule* capsule, double* data, int data_len);

ACADOS_SYMBOL_EXPORT ocp_nlp_in *MPC_acados_get_nlp_in(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *MPC_acados_get_nlp_out(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_out *MPC_acados_get_sens_out(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_solver *MPC_acados_get_nlp_solver(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_config *MPC_acados_get_nlp_config(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT void *MPC_acados_get_nlp_opts(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_dims *MPC_acados_get_nlp_dims(MPC_solver_capsule * capsule);
ACADOS_SYMBOL_EXPORT ocp_nlp_plan_t *MPC_acados_get_nlp_plan(MPC_solver_capsule * capsule);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // ACADOS_SOLVER_MPC_H_
