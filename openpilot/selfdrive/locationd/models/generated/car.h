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
void car_err_fun(double *nom_x, double *delta_x, double *out_3902054385651610948);
void car_inv_err_fun(double *nom_x, double *true_x, double *out_7221017745442494637);
void car_H_mod_fun(double *state, double *out_8594592815843612267);
void car_f_fun(double *state, double dt, double *out_4995022161933062950);
void car_F_fun(double *state, double dt, double *out_7354742633820484157);
void car_h_25(double *state, double *unused, double *out_304529159404200756);
void car_H_25(double *state, double *unused, double *out_6526067530082899511);
void car_h_24(double *state, double *unused, double *out_4991986849412285805);
void car_H_24(double *state, double *unused, double *out_325034850231738085);
void car_h_30(double *state, double *unused, double *out_3557154317024300896);
void car_H_30(double *state, double *unused, double *out_5003986202135035350);
void car_h_26(double *state, double *unused, double *out_5937325689658519245);
void car_H_26(double *state, double *unused, double *out_2784564211208843287);
void car_h_27(double *state, double *unused, double *out_2427357724775516750);
void car_H_27(double *state, double *unused, double *out_4221965271139234530);
void car_h_29(double *state, double *unused, double *out_4160470201700778413);
void car_H_29(double *state, double *unused, double *out_2508602544269683497);
void car_h_28(double *state, double *unused, double *out_8683182446734564004);
void car_H_28(double *state, double *unused, double *out_4472232815835009748);
void car_h_31(double *state, double *unused, double *out_7380263553019166871);
void car_H_31(double *state, double *unused, double *out_6556713491959859939);
void car_predict(double *in_x, double *in_P, double *in_Q, double dt);
void car_set_rotational_inertia(double x);
void car_set_center_to_front(double x);
void car_set_center_to_rear(double x);
void car_set_stiffness_front(double x);
void car_set_stiffness_rear(double x);
}