/*
 * Copyright (c) The acados authors.
 *
 * This file is part of acados.
 *
 * Licensed under the 2-Clause BSD License.
 */

#ifndef MPC_MODEL
#define MPC_MODEL

#ifdef __cplusplus
extern "C" {
#endif




int MPC_dyn_disc_phi_fun(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int MPC_dyn_disc_phi_fun_work(int *, int *, int *, int *);
const int *MPC_dyn_disc_phi_fun_sparsity_in(int);
const int *MPC_dyn_disc_phi_fun_sparsity_out(int);
int MPC_dyn_disc_phi_fun_n_in(void);
int MPC_dyn_disc_phi_fun_n_out(void);

int MPC_dyn_disc_phi_fun_jac(const real_t** arg, real_t** res, int* iw, real_t* w, void *mem);
int MPC_dyn_disc_phi_fun_jac_work(int *, int *, int *, int *);
const int *MPC_dyn_disc_phi_fun_jac_sparsity_in(int);
const int *MPC_dyn_disc_phi_fun_jac_sparsity_out(int);
int MPC_dyn_disc_phi_fun_jac_n_in(void);
int MPC_dyn_disc_phi_fun_jac_n_out(void);












#ifdef __cplusplus
} /* extern "C" */
#endif

#endif  // MPC_MODEL
