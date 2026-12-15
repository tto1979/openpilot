#include "car.h"

namespace {
#define DIM 9
#define EDIM 9
#define MEDIM 9
typedef void (*Hfun)(double *, double *, double *);

double rotational_inertia;

void set_rotational_inertia(double x){ rotational_inertia = x;}

double center_to_front;

void set_center_to_front(double x){ center_to_front = x;}

double center_to_rear;

void set_center_to_rear(double x){ center_to_rear = x;}

double stiffness_front;

void set_stiffness_front(double x){ stiffness_front = x;}

double stiffness_rear;

void set_stiffness_rear(double x){ stiffness_rear = x;}
const static double MAHA_THRESH_25 = 3.8414588206941227;
const static double MAHA_THRESH_24 = 5.991464547107981;
const static double MAHA_THRESH_30 = 3.8414588206941227;
const static double MAHA_THRESH_26 = 3.8414588206941227;
const static double MAHA_THRESH_27 = 3.8414588206941227;
const static double MAHA_THRESH_29 = 3.8414588206941227;
const static double MAHA_THRESH_28 = 3.8414588206941227;
const static double MAHA_THRESH_31 = 3.8414588206941227;

/******************************************************************************
 *                      Code generated with SymPy 1.14.0                      *
 *                                                                            *
 *              See http://www.sympy.org/ for more information.               *
 *                                                                            *
 *                         This file is part of 'ekf'                         *
 ******************************************************************************/
void err_fun(double *nom_x, double *delta_x, double *out_3902054385651610948) {
   out_3902054385651610948[0] = delta_x[0] + nom_x[0];
   out_3902054385651610948[1] = delta_x[1] + nom_x[1];
   out_3902054385651610948[2] = delta_x[2] + nom_x[2];
   out_3902054385651610948[3] = delta_x[3] + nom_x[3];
   out_3902054385651610948[4] = delta_x[4] + nom_x[4];
   out_3902054385651610948[5] = delta_x[5] + nom_x[5];
   out_3902054385651610948[6] = delta_x[6] + nom_x[6];
   out_3902054385651610948[7] = delta_x[7] + nom_x[7];
   out_3902054385651610948[8] = delta_x[8] + nom_x[8];
}
void inv_err_fun(double *nom_x, double *true_x, double *out_7221017745442494637) {
   out_7221017745442494637[0] = -nom_x[0] + true_x[0];
   out_7221017745442494637[1] = -nom_x[1] + true_x[1];
   out_7221017745442494637[2] = -nom_x[2] + true_x[2];
   out_7221017745442494637[3] = -nom_x[3] + true_x[3];
   out_7221017745442494637[4] = -nom_x[4] + true_x[4];
   out_7221017745442494637[5] = -nom_x[5] + true_x[5];
   out_7221017745442494637[6] = -nom_x[6] + true_x[6];
   out_7221017745442494637[7] = -nom_x[7] + true_x[7];
   out_7221017745442494637[8] = -nom_x[8] + true_x[8];
}
void H_mod_fun(double *state, double *out_8594592815843612267) {
   out_8594592815843612267[0] = 1.0;
   out_8594592815843612267[1] = 0.0;
   out_8594592815843612267[2] = 0.0;
   out_8594592815843612267[3] = 0.0;
   out_8594592815843612267[4] = 0.0;
   out_8594592815843612267[5] = 0.0;
   out_8594592815843612267[6] = 0.0;
   out_8594592815843612267[7] = 0.0;
   out_8594592815843612267[8] = 0.0;
   out_8594592815843612267[9] = 0.0;
   out_8594592815843612267[10] = 1.0;
   out_8594592815843612267[11] = 0.0;
   out_8594592815843612267[12] = 0.0;
   out_8594592815843612267[13] = 0.0;
   out_8594592815843612267[14] = 0.0;
   out_8594592815843612267[15] = 0.0;
   out_8594592815843612267[16] = 0.0;
   out_8594592815843612267[17] = 0.0;
   out_8594592815843612267[18] = 0.0;
   out_8594592815843612267[19] = 0.0;
   out_8594592815843612267[20] = 1.0;
   out_8594592815843612267[21] = 0.0;
   out_8594592815843612267[22] = 0.0;
   out_8594592815843612267[23] = 0.0;
   out_8594592815843612267[24] = 0.0;
   out_8594592815843612267[25] = 0.0;
   out_8594592815843612267[26] = 0.0;
   out_8594592815843612267[27] = 0.0;
   out_8594592815843612267[28] = 0.0;
   out_8594592815843612267[29] = 0.0;
   out_8594592815843612267[30] = 1.0;
   out_8594592815843612267[31] = 0.0;
   out_8594592815843612267[32] = 0.0;
   out_8594592815843612267[33] = 0.0;
   out_8594592815843612267[34] = 0.0;
   out_8594592815843612267[35] = 0.0;
   out_8594592815843612267[36] = 0.0;
   out_8594592815843612267[37] = 0.0;
   out_8594592815843612267[38] = 0.0;
   out_8594592815843612267[39] = 0.0;
   out_8594592815843612267[40] = 1.0;
   out_8594592815843612267[41] = 0.0;
   out_8594592815843612267[42] = 0.0;
   out_8594592815843612267[43] = 0.0;
   out_8594592815843612267[44] = 0.0;
   out_8594592815843612267[45] = 0.0;
   out_8594592815843612267[46] = 0.0;
   out_8594592815843612267[47] = 0.0;
   out_8594592815843612267[48] = 0.0;
   out_8594592815843612267[49] = 0.0;
   out_8594592815843612267[50] = 1.0;
   out_8594592815843612267[51] = 0.0;
   out_8594592815843612267[52] = 0.0;
   out_8594592815843612267[53] = 0.0;
   out_8594592815843612267[54] = 0.0;
   out_8594592815843612267[55] = 0.0;
   out_8594592815843612267[56] = 0.0;
   out_8594592815843612267[57] = 0.0;
   out_8594592815843612267[58] = 0.0;
   out_8594592815843612267[59] = 0.0;
   out_8594592815843612267[60] = 1.0;
   out_8594592815843612267[61] = 0.0;
   out_8594592815843612267[62] = 0.0;
   out_8594592815843612267[63] = 0.0;
   out_8594592815843612267[64] = 0.0;
   out_8594592815843612267[65] = 0.0;
   out_8594592815843612267[66] = 0.0;
   out_8594592815843612267[67] = 0.0;
   out_8594592815843612267[68] = 0.0;
   out_8594592815843612267[69] = 0.0;
   out_8594592815843612267[70] = 1.0;
   out_8594592815843612267[71] = 0.0;
   out_8594592815843612267[72] = 0.0;
   out_8594592815843612267[73] = 0.0;
   out_8594592815843612267[74] = 0.0;
   out_8594592815843612267[75] = 0.0;
   out_8594592815843612267[76] = 0.0;
   out_8594592815843612267[77] = 0.0;
   out_8594592815843612267[78] = 0.0;
   out_8594592815843612267[79] = 0.0;
   out_8594592815843612267[80] = 1.0;
}
void f_fun(double *state, double dt, double *out_4995022161933062950) {
   out_4995022161933062950[0] = state[0];
   out_4995022161933062950[1] = state[1];
   out_4995022161933062950[2] = state[2];
   out_4995022161933062950[3] = state[3];
   out_4995022161933062950[4] = state[4];
   out_4995022161933062950[5] = dt*(stiffness_front*(-state[2] - state[3] + state[7])*state[0]/state[1] + (-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/state[4] + ((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4])*state[6] - 9.8100000000000005*state[8]) + state[5];
   out_4995022161933062950[6] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*state[4])) + state[6];
   out_4995022161933062950[7] = state[7];
   out_4995022161933062950[8] = state[8];
}
void F_fun(double *state, double dt, double *out_7354742633820484157) {
   out_7354742633820484157[0] = 1;
   out_7354742633820484157[1] = 0;
   out_7354742633820484157[2] = 0;
   out_7354742633820484157[3] = 0;
   out_7354742633820484157[4] = 0;
   out_7354742633820484157[5] = 0;
   out_7354742633820484157[6] = 0;
   out_7354742633820484157[7] = 0;
   out_7354742633820484157[8] = 0;
   out_7354742633820484157[9] = 0;
   out_7354742633820484157[10] = 1;
   out_7354742633820484157[11] = 0;
   out_7354742633820484157[12] = 0;
   out_7354742633820484157[13] = 0;
   out_7354742633820484157[14] = 0;
   out_7354742633820484157[15] = 0;
   out_7354742633820484157[16] = 0;
   out_7354742633820484157[17] = 0;
   out_7354742633820484157[18] = 0;
   out_7354742633820484157[19] = 0;
   out_7354742633820484157[20] = 1;
   out_7354742633820484157[21] = 0;
   out_7354742633820484157[22] = 0;
   out_7354742633820484157[23] = 0;
   out_7354742633820484157[24] = 0;
   out_7354742633820484157[25] = 0;
   out_7354742633820484157[26] = 0;
   out_7354742633820484157[27] = 0;
   out_7354742633820484157[28] = 0;
   out_7354742633820484157[29] = 0;
   out_7354742633820484157[30] = 1;
   out_7354742633820484157[31] = 0;
   out_7354742633820484157[32] = 0;
   out_7354742633820484157[33] = 0;
   out_7354742633820484157[34] = 0;
   out_7354742633820484157[35] = 0;
   out_7354742633820484157[36] = 0;
   out_7354742633820484157[37] = 0;
   out_7354742633820484157[38] = 0;
   out_7354742633820484157[39] = 0;
   out_7354742633820484157[40] = 1;
   out_7354742633820484157[41] = 0;
   out_7354742633820484157[42] = 0;
   out_7354742633820484157[43] = 0;
   out_7354742633820484157[44] = 0;
   out_7354742633820484157[45] = dt*(stiffness_front*(-state[2] - state[3] + state[7])/state[1] + (-stiffness_front - stiffness_rear)*state[5]/state[4] + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[6]/state[4]);
   out_7354742633820484157[46] = -dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/pow(state[1], 2);
   out_7354742633820484157[47] = -dt*stiffness_front*state[0]/state[1];
   out_7354742633820484157[48] = -dt*stiffness_front*state[0]/state[1];
   out_7354742633820484157[49] = dt*(-(-stiffness_front*state[0] - stiffness_rear*state[0])*state[5]/pow(state[4], 2) + (-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/pow(state[4], 2) - 1)*state[6]);
   out_7354742633820484157[50] = dt*(-stiffness_front*state[0] - stiffness_rear*state[0])/state[4] + 1;
   out_7354742633820484157[51] = dt*((-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/state[4] - state[4]);
   out_7354742633820484157[52] = dt*stiffness_front*state[0]/state[1];
   out_7354742633820484157[53] = -9.8100000000000005*dt;
   out_7354742633820484157[54] = dt*(center_to_front*stiffness_front*(-state[2] - state[3] + state[7])/(rotational_inertia*state[1]) + (-center_to_front*stiffness_front + center_to_rear*stiffness_rear)*state[5]/(rotational_inertia*state[4]) + (-pow(center_to_front, 2)*stiffness_front - pow(center_to_rear, 2)*stiffness_rear)*state[6]/(rotational_inertia*state[4]));
   out_7354742633820484157[55] = -center_to_front*dt*stiffness_front*(-state[2] - state[3] + state[7])*state[0]/(rotational_inertia*pow(state[1], 2));
   out_7354742633820484157[56] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_7354742633820484157[57] = -center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_7354742633820484157[58] = dt*(-(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])*state[5]/(rotational_inertia*pow(state[4], 2)) - (-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])*state[6]/(rotational_inertia*pow(state[4], 2)));
   out_7354742633820484157[59] = dt*(-center_to_front*stiffness_front*state[0] + center_to_rear*stiffness_rear*state[0])/(rotational_inertia*state[4]);
   out_7354742633820484157[60] = dt*(-pow(center_to_front, 2)*stiffness_front*state[0] - pow(center_to_rear, 2)*stiffness_rear*state[0])/(rotational_inertia*state[4]) + 1;
   out_7354742633820484157[61] = center_to_front*dt*stiffness_front*state[0]/(rotational_inertia*state[1]);
   out_7354742633820484157[62] = 0;
   out_7354742633820484157[63] = 0;
   out_7354742633820484157[64] = 0;
   out_7354742633820484157[65] = 0;
   out_7354742633820484157[66] = 0;
   out_7354742633820484157[67] = 0;
   out_7354742633820484157[68] = 0;
   out_7354742633820484157[69] = 0;
   out_7354742633820484157[70] = 1;
   out_7354742633820484157[71] = 0;
   out_7354742633820484157[72] = 0;
   out_7354742633820484157[73] = 0;
   out_7354742633820484157[74] = 0;
   out_7354742633820484157[75] = 0;
   out_7354742633820484157[76] = 0;
   out_7354742633820484157[77] = 0;
   out_7354742633820484157[78] = 0;
   out_7354742633820484157[79] = 0;
   out_7354742633820484157[80] = 1;
}
void h_25(double *state, double *unused, double *out_304529159404200756) {
   out_304529159404200756[0] = state[6];
}
void H_25(double *state, double *unused, double *out_6526067530082899511) {
   out_6526067530082899511[0] = 0;
   out_6526067530082899511[1] = 0;
   out_6526067530082899511[2] = 0;
   out_6526067530082899511[3] = 0;
   out_6526067530082899511[4] = 0;
   out_6526067530082899511[5] = 0;
   out_6526067530082899511[6] = 1;
   out_6526067530082899511[7] = 0;
   out_6526067530082899511[8] = 0;
}
void h_24(double *state, double *unused, double *out_4991986849412285805) {
   out_4991986849412285805[0] = state[4];
   out_4991986849412285805[1] = state[5];
}
void H_24(double *state, double *unused, double *out_325034850231738085) {
   out_325034850231738085[0] = 0;
   out_325034850231738085[1] = 0;
   out_325034850231738085[2] = 0;
   out_325034850231738085[3] = 0;
   out_325034850231738085[4] = 1;
   out_325034850231738085[5] = 0;
   out_325034850231738085[6] = 0;
   out_325034850231738085[7] = 0;
   out_325034850231738085[8] = 0;
   out_325034850231738085[9] = 0;
   out_325034850231738085[10] = 0;
   out_325034850231738085[11] = 0;
   out_325034850231738085[12] = 0;
   out_325034850231738085[13] = 0;
   out_325034850231738085[14] = 1;
   out_325034850231738085[15] = 0;
   out_325034850231738085[16] = 0;
   out_325034850231738085[17] = 0;
}
void h_30(double *state, double *unused, double *out_3557154317024300896) {
   out_3557154317024300896[0] = state[4];
}
void H_30(double *state, double *unused, double *out_5003986202135035350) {
   out_5003986202135035350[0] = 0;
   out_5003986202135035350[1] = 0;
   out_5003986202135035350[2] = 0;
   out_5003986202135035350[3] = 0;
   out_5003986202135035350[4] = 1;
   out_5003986202135035350[5] = 0;
   out_5003986202135035350[6] = 0;
   out_5003986202135035350[7] = 0;
   out_5003986202135035350[8] = 0;
}
void h_26(double *state, double *unused, double *out_5937325689658519245) {
   out_5937325689658519245[0] = state[7];
}
void H_26(double *state, double *unused, double *out_2784564211208843287) {
   out_2784564211208843287[0] = 0;
   out_2784564211208843287[1] = 0;
   out_2784564211208843287[2] = 0;
   out_2784564211208843287[3] = 0;
   out_2784564211208843287[4] = 0;
   out_2784564211208843287[5] = 0;
   out_2784564211208843287[6] = 0;
   out_2784564211208843287[7] = 1;
   out_2784564211208843287[8] = 0;
}
void h_27(double *state, double *unused, double *out_2427357724775516750) {
   out_2427357724775516750[0] = state[3];
}
void H_27(double *state, double *unused, double *out_4221965271139234530) {
   out_4221965271139234530[0] = 0;
   out_4221965271139234530[1] = 0;
   out_4221965271139234530[2] = 0;
   out_4221965271139234530[3] = 1;
   out_4221965271139234530[4] = 0;
   out_4221965271139234530[5] = 0;
   out_4221965271139234530[6] = 0;
   out_4221965271139234530[7] = 0;
   out_4221965271139234530[8] = 0;
}
void h_29(double *state, double *unused, double *out_4160470201700778413) {
   out_4160470201700778413[0] = state[1];
}
void H_29(double *state, double *unused, double *out_2508602544269683497) {
   out_2508602544269683497[0] = 0;
   out_2508602544269683497[1] = 1;
   out_2508602544269683497[2] = 0;
   out_2508602544269683497[3] = 0;
   out_2508602544269683497[4] = 0;
   out_2508602544269683497[5] = 0;
   out_2508602544269683497[6] = 0;
   out_2508602544269683497[7] = 0;
   out_2508602544269683497[8] = 0;
}
void h_28(double *state, double *unused, double *out_8683182446734564004) {
   out_8683182446734564004[0] = state[0];
}
void H_28(double *state, double *unused, double *out_4472232815835009748) {
   out_4472232815835009748[0] = 1;
   out_4472232815835009748[1] = 0;
   out_4472232815835009748[2] = 0;
   out_4472232815835009748[3] = 0;
   out_4472232815835009748[4] = 0;
   out_4472232815835009748[5] = 0;
   out_4472232815835009748[6] = 0;
   out_4472232815835009748[7] = 0;
   out_4472232815835009748[8] = 0;
}
void h_31(double *state, double *unused, double *out_7380263553019166871) {
   out_7380263553019166871[0] = state[8];
}
void H_31(double *state, double *unused, double *out_6556713491959859939) {
   out_6556713491959859939[0] = 0;
   out_6556713491959859939[1] = 0;
   out_6556713491959859939[2] = 0;
   out_6556713491959859939[3] = 0;
   out_6556713491959859939[4] = 0;
   out_6556713491959859939[5] = 0;
   out_6556713491959859939[6] = 0;
   out_6556713491959859939[7] = 0;
   out_6556713491959859939[8] = 1;
}
#include <eigen3/Eigen/Dense>
#include <iostream>

typedef Eigen::Matrix<double, DIM, DIM, Eigen::RowMajor> DDM;
typedef Eigen::Matrix<double, EDIM, EDIM, Eigen::RowMajor> EEM;
typedef Eigen::Matrix<double, DIM, EDIM, Eigen::RowMajor> DEM;

void predict(double *in_x, double *in_P, double *in_Q, double dt) {
  typedef Eigen::Matrix<double, MEDIM, MEDIM, Eigen::RowMajor> RRM;

  double nx[DIM] = {0};
  double in_F[EDIM*EDIM] = {0};

  // functions from sympy
  f_fun(in_x, dt, nx);
  F_fun(in_x, dt, in_F);


  EEM F(in_F);
  EEM P(in_P);
  EEM Q(in_Q);

  RRM F_main = F.topLeftCorner(MEDIM, MEDIM);
  P.topLeftCorner(MEDIM, MEDIM) = (F_main * P.topLeftCorner(MEDIM, MEDIM)) * F_main.transpose();
  P.topRightCorner(MEDIM, EDIM - MEDIM) = F_main * P.topRightCorner(MEDIM, EDIM - MEDIM);
  P.bottomLeftCorner(EDIM - MEDIM, MEDIM) = P.bottomLeftCorner(EDIM - MEDIM, MEDIM) * F_main.transpose();

  P = P + dt*Q;

  // copy out state
  memcpy(in_x, nx, DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
}

// note: extra_args dim only correct when null space projecting
// otherwise 1
template <int ZDIM, int EADIM, bool MAHA_TEST>
void update(double *in_x, double *in_P, Hfun h_fun, Hfun H_fun, Hfun Hea_fun, double *in_z, double *in_R, double *in_ea, double MAHA_THRESHOLD) {
  typedef Eigen::Matrix<double, ZDIM, ZDIM, Eigen::RowMajor> ZZM;
  typedef Eigen::Matrix<double, ZDIM, DIM, Eigen::RowMajor> ZDM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, EDIM, Eigen::RowMajor> XEM;
  //typedef Eigen::Matrix<double, EDIM, ZDIM, Eigen::RowMajor> EZM;
  typedef Eigen::Matrix<double, Eigen::Dynamic, 1> X1M;
  typedef Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor> XXM;

  double in_hx[ZDIM] = {0};
  double in_H[ZDIM * DIM] = {0};
  double in_H_mod[EDIM * DIM] = {0};
  double delta_x[EDIM] = {0};
  double x_new[DIM] = {0};


  // state x, P
  Eigen::Matrix<double, ZDIM, 1> z(in_z);
  EEM P(in_P);
  ZZM pre_R(in_R);

  // functions from sympy
  h_fun(in_x, in_ea, in_hx);
  H_fun(in_x, in_ea, in_H);
  ZDM pre_H(in_H);

  // get y (y = z - hx)
  Eigen::Matrix<double, ZDIM, 1> pre_y(in_hx); pre_y = z - pre_y;
  X1M y; XXM H; XXM R;
  if (Hea_fun){
    typedef Eigen::Matrix<double, ZDIM, EADIM, Eigen::RowMajor> ZAM;
    double in_Hea[ZDIM * EADIM] = {0};
    Hea_fun(in_x, in_ea, in_Hea);
    ZAM Hea(in_Hea);
    XXM A = Hea.transpose().fullPivLu().kernel();


    y = A.transpose() * pre_y;
    H = A.transpose() * pre_H;
    R = A.transpose() * pre_R * A;
  } else {
    y = pre_y;
    H = pre_H;
    R = pre_R;
  }
  // get modified H
  H_mod_fun(in_x, in_H_mod);
  DEM H_mod(in_H_mod);
  XEM H_err = H * H_mod;

  // Do mahalobis distance test
  if (MAHA_TEST){
    XXM a = (H_err * P * H_err.transpose() + R).inverse();
    double maha_dist = y.transpose() * a * y;
    if (maha_dist > MAHA_THRESHOLD){
      R = 1.0e16 * R;
    }
  }

  // Outlier resilient weighting
  double weight = 1;//(1.5)/(1 + y.squaredNorm()/R.sum());

  // kalman gains and I_KH
  XXM S = ((H_err * P) * H_err.transpose()) + R/weight;
  XEM KT = S.fullPivLu().solve(H_err * P.transpose());
  //EZM K = KT.transpose(); TODO: WHY DOES THIS NOT COMPILE?
  //EZM K = S.fullPivLu().solve(H_err * P.transpose()).transpose();
  //std::cout << "Here is the matrix rot:\n" << K << std::endl;
  EEM I_KH = Eigen::Matrix<double, EDIM, EDIM>::Identity() - (KT.transpose() * H_err);

  // update state by injecting dx
  Eigen::Matrix<double, EDIM, 1> dx(delta_x);
  dx  = (KT.transpose() * y);
  memcpy(delta_x, dx.data(), EDIM * sizeof(double));
  err_fun(in_x, delta_x, x_new);
  Eigen::Matrix<double, DIM, 1> x(x_new);

  // update cov
  P = ((I_KH * P) * I_KH.transpose()) + ((KT.transpose() * R) * KT);

  // copy out state
  memcpy(in_x, x.data(), DIM * sizeof(double));
  memcpy(in_P, P.data(), EDIM * EDIM * sizeof(double));
  memcpy(in_z, y.data(), y.rows() * sizeof(double));
}




}
extern "C" {

void car_update_25(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_25, H_25, NULL, in_z, in_R, in_ea, MAHA_THRESH_25);
}
void car_update_24(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<2, 3, 0>(in_x, in_P, h_24, H_24, NULL, in_z, in_R, in_ea, MAHA_THRESH_24);
}
void car_update_30(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_30, H_30, NULL, in_z, in_R, in_ea, MAHA_THRESH_30);
}
void car_update_26(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_26, H_26, NULL, in_z, in_R, in_ea, MAHA_THRESH_26);
}
void car_update_27(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_27, H_27, NULL, in_z, in_R, in_ea, MAHA_THRESH_27);
}
void car_update_29(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_29, H_29, NULL, in_z, in_R, in_ea, MAHA_THRESH_29);
}
void car_update_28(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_28, H_28, NULL, in_z, in_R, in_ea, MAHA_THRESH_28);
}
void car_update_31(double *in_x, double *in_P, double *in_z, double *in_R, double *in_ea) {
  update<1, 3, 0>(in_x, in_P, h_31, H_31, NULL, in_z, in_R, in_ea, MAHA_THRESH_31);
}
void car_err_fun(double *nom_x, double *delta_x, double *out_3902054385651610948) {
  err_fun(nom_x, delta_x, out_3902054385651610948);
}
void car_inv_err_fun(double *nom_x, double *true_x, double *out_7221017745442494637) {
  inv_err_fun(nom_x, true_x, out_7221017745442494637);
}
void car_H_mod_fun(double *state, double *out_8594592815843612267) {
  H_mod_fun(state, out_8594592815843612267);
}
void car_f_fun(double *state, double dt, double *out_4995022161933062950) {
  f_fun(state,  dt, out_4995022161933062950);
}
void car_F_fun(double *state, double dt, double *out_7354742633820484157) {
  F_fun(state,  dt, out_7354742633820484157);
}
void car_h_25(double *state, double *unused, double *out_304529159404200756) {
  h_25(state, unused, out_304529159404200756);
}
void car_H_25(double *state, double *unused, double *out_6526067530082899511) {
  H_25(state, unused, out_6526067530082899511);
}
void car_h_24(double *state, double *unused, double *out_4991986849412285805) {
  h_24(state, unused, out_4991986849412285805);
}
void car_H_24(double *state, double *unused, double *out_325034850231738085) {
  H_24(state, unused, out_325034850231738085);
}
void car_h_30(double *state, double *unused, double *out_3557154317024300896) {
  h_30(state, unused, out_3557154317024300896);
}
void car_H_30(double *state, double *unused, double *out_5003986202135035350) {
  H_30(state, unused, out_5003986202135035350);
}
void car_h_26(double *state, double *unused, double *out_5937325689658519245) {
  h_26(state, unused, out_5937325689658519245);
}
void car_H_26(double *state, double *unused, double *out_2784564211208843287) {
  H_26(state, unused, out_2784564211208843287);
}
void car_h_27(double *state, double *unused, double *out_2427357724775516750) {
  h_27(state, unused, out_2427357724775516750);
}
void car_H_27(double *state, double *unused, double *out_4221965271139234530) {
  H_27(state, unused, out_4221965271139234530);
}
void car_h_29(double *state, double *unused, double *out_4160470201700778413) {
  h_29(state, unused, out_4160470201700778413);
}
void car_H_29(double *state, double *unused, double *out_2508602544269683497) {
  H_29(state, unused, out_2508602544269683497);
}
void car_h_28(double *state, double *unused, double *out_8683182446734564004) {
  h_28(state, unused, out_8683182446734564004);
}
void car_H_28(double *state, double *unused, double *out_4472232815835009748) {
  H_28(state, unused, out_4472232815835009748);
}
void car_h_31(double *state, double *unused, double *out_7380263553019166871) {
  h_31(state, unused, out_7380263553019166871);
}
void car_H_31(double *state, double *unused, double *out_6556713491959859939) {
  H_31(state, unused, out_6556713491959859939);
}
void car_predict(double *in_x, double *in_P, double *in_Q, double dt) {
  predict(in_x, in_P, in_Q, dt);
}
void car_set_rotational_inertia(double x) {
  set_rotational_inertia(x);
}
void car_set_center_to_front(double x) {
  set_center_to_front(x);
}
void car_set_center_to_rear(double x) {
  set_center_to_rear(x);
}
void car_set_stiffness_front(double x) {
  set_stiffness_front(x);
}
void car_set_stiffness_rear(double x) {
  set_stiffness_rear(x);
}
}

const EKF car = {
  .name = "car",
  .kinds = { 25, 24, 30, 26, 27, 29, 28, 31 },
  .feature_kinds = {  },
  .f_fun = car_f_fun,
  .F_fun = car_F_fun,
  .err_fun = car_err_fun,
  .inv_err_fun = car_inv_err_fun,
  .H_mod_fun = car_H_mod_fun,
  .predict = car_predict,
  .hs = {
    { 25, car_h_25 },
    { 24, car_h_24 },
    { 30, car_h_30 },
    { 26, car_h_26 },
    { 27, car_h_27 },
    { 29, car_h_29 },
    { 28, car_h_28 },
    { 31, car_h_31 },
  },
  .Hs = {
    { 25, car_H_25 },
    { 24, car_H_24 },
    { 30, car_H_30 },
    { 26, car_H_26 },
    { 27, car_H_27 },
    { 29, car_H_29 },
    { 28, car_H_28 },
    { 31, car_H_31 },
  },
  .updates = {
    { 25, car_update_25 },
    { 24, car_update_24 },
    { 30, car_update_30 },
    { 26, car_update_26 },
    { 27, car_update_27 },
    { 29, car_update_29 },
    { 28, car_update_28 },
    { 31, car_update_31 },
  },
  .Hes = {
  },
  .sets = {
    { "rotational_inertia", car_set_rotational_inertia },
    { "center_to_front", car_set_center_to_front },
    { "center_to_rear", car_set_center_to_rear },
    { "stiffness_front", car_set_stiffness_front },
    { "stiffness_rear", car_set_stiffness_rear },
  },
  .extra_routines = {
  },
};

ekf_lib_init(car)
