#pragma once
#include "rednose/helpers/ekf.h"
extern "C" {
void live_update_4(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_9(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_10(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_12(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_35(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_32(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_13(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_14(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_update_33(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea);
void live_H(double *in_vec, double *out_4829392982893128495);
void live_err_fun(double *nom_x, double *delta_x, double *out_6951666152682210103);
void live_inv_err_fun(double *nom_x, double *true_x, double *out_177920469990746792);
void live_H_mod_fun(double *state, double *out_4604732758082392605);
void live_f_fun(double *state, double dt, double *out_2544237019971066791);
void live_F_fun(double *state, double dt, double *out_1480770282029986810);
void live_h_4(double *state, double *unused, double *out_2988064644636210524);
void live_H_4(double *state, double *unused, double *out_1146949771117538066);
void live_h_9(double *state, double *unused, double *out_390125553804178999);
void live_H_9(double *state, double *unused, double *out_6140269164146909404);
void live_h_10(double *state, double *unused, double *out_8501499864793291049);
void live_H_10(double *state, double *unused, double *out_3690299709310462714);
void live_h_12(double *state, double *unused, double *out_3069322408523902739);
void live_H_12(double *state, double *unused, double *out_7528208148160271062);
void live_h_35(double *state, double *unused, double *out_6753762436648328859);
void live_H_35(double *state, double *unused, double *out_2219712286255069310);
void live_h_32(double *state, double *unused, double *out_8555606023574714683);
void live_H_32(double *state, double *unused, double *out_4160550623588078111);
void live_h_13(double *state, double *unused, double *out_5276712777211148308);
void live_H_13(double *state, double *unused, double *out_9029422653846642329);
void live_h_14(double *state, double *unused, double *out_390125553804178999);
void live_H_14(double *state, double *unused, double *out_6140269164146909404);
void live_h_33(double *state, double *unused, double *out_4948832607247991373);
void live_H_33(double *state, double *unused, double *out_5370269290893926914);
void live_predict(double *in_x, double *in_P, double *in_Q, double dt);
}