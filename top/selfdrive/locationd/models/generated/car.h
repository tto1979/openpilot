#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void car_err_fun(double *nom_x, double *delta_x, double *out_4900362442801040647);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_8983520741571283277);
void car_H_mod_fun(double *state, double *out_7022349130030240653);
void car_f_fun(double *state, double dt, double *out_3820240466956088219);
void car_F_fun(double *state, double dt, double *out_7262279083381959131);
void car_h_25(double *state, double *unused, double *out_3865253715396725991);
void car_H_25(double *state, double *unused, double *out_3499368480040748976);
void car_h_24(double *state, double *unused, double *out_1118964929975838709);
void car_H_24(double *state, double *unused, double *out_5672018079046248542);
void car_h_30(double *state, double *unused, double *out_4022440383747855136);
void car_H_30(double *state, double *unused, double *out_8027064810168357174);
void car_h_26(double *state, double *unused, double *out_7488129094602985623);
void car_H_26(double *state, double *unused, double *out_7240871798914805200);
void car_h_27(double *state, double *unused, double *out_560107199901505542);
void car_H_27(double *state, double *unused, double *out_5803470738984413957);
void car_h_29(double *state, double *unused, double *out_4965950236649517571);
void car_H_29(double *state, double *unused, double *out_7516833465853964990);
void car_h_28(double *state, double *unused, double *out_7845549619742721111);
void car_H_28(double *state, double *unused, double *out_5553203194288638739);
void car_h_31(double *state, double *unused, double *out_3680658213028994325);
void car_H_31(double *state, double *unused, double *out_3468722518163788548);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_mass(double x);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}