#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void pose_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void pose_err_fun(double *nom_x, double *delta_x, double *out_2623323252750508767);
void pose_inv_err_fun(double *nom_x, double *true_x, double *out_4205322158934474469);
void pose_H_mod_fun(double *state, double *out_7846615250610171865);
void pose_f_fun(double *state, double dt, double *out_6714824232563263878);
void pose_F_fun(double *state, double dt, double *out_2057172726372547180);
void pose_h_4(double *state, double *unused, double *out_7347856003364347777);
void pose_H_4(double *state, double *unused, double *out_7399718921997909727);
void pose_h_10(double *state, double *unused, double *out_4173769564638959421);
void pose_H_10(double *state, double *unused, double *out_1154735065032583786);
void pose_h_13(double *state, double *unused, double *out_4334661948645450655);
void pose_H_13(double *state, double *unused, double *out_3436393943394940960);
void pose_h_14(double *state, double *unused, double *out_3181957715535231477);
void pose_H_14(double *state, double *unused, double *out_4316930489702537431);
void pose_predict(double *in_x, double *in_P, double *in_Q, double dt);
}