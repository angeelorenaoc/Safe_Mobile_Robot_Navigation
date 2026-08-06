/*
 * kalman_filter.c
 *
 *  Created on: May 27, 2026
 *      Author: angee
 */


#include "kalman_filter.h"
//Falta terminar

void KalmanFilter_Init(KalmanFilter_t* kf) {

	kf->measnoise = 0.0538;  //Ruido en la medicion de corriente (A)
    kf->modelnoise = 100;   //Incertidumbre del modelo

    kf->dt = 0.001;
    kf->R = 500;
    kf->L = 50;
    kf->Km = 0.0285;
    kf->J = 0.0295;
    kf->b = 0.3;
    kf->u = 0.0;

    // Matriz A (Discreta)
    kf->A[0][0] = 0.99;
	kf->A[0][1] = -0.0;
	kf->A[1][0] = 0.0;
	kf->A[1][1] = 0.9899;

	// Matriz B(Discreta)
    kf->B[0][0] = 0.199e-4;
	kf->B[1][0] = 0.000;

	// Matriz C(Discreta)
	kf->C[0][0] = 1;
	kf->C[1][0] = 0;
    kf->R_measure = kf->measnoise;  // Ruido de medición

    kf->Q[0][0] = 0.0009f;
    kf->Q[0][1] = 0.0f;
    kf->Q[1][0] = 0.0f;
    kf->Q[1][1] = 0.0009f;

	// Matriz P_aux (Incertidumbre del modelo)
	kf->P_aux[0][0] = pow(kf->modelnoise, 2)*(pow(kf->dt, 4)/4);
	kf->P_aux[0][1] = pow(kf->modelnoise, 2)*(pow(kf->dt, 3)/2);
	kf->P_aux[1][0] = pow(kf->modelnoise, 2)*(pow(kf->dt, 3)/2);
	kf->P_aux[1][1] = pow(kf->modelnoise, 2)*(pow(kf->dt, 2));

	kf->P[0][0] = 1.0f;
	kf->P[0][1] = 0.0f;
	kf->P[1][0] = 0.0f;
	kf->P[1][1] = 1.0f;

}

float KalmanFilter_Update(KalmanFilter_t* kf, float current_meas, float omega_meas) {

    float x1_k_1, x2_k_1;

    x1_k_1 = kf->A[0][0] * kf->xh[0][0] + kf->A[0][1] * kf->xh[1][0] + kf->B[0][0] * kf->u;
    x2_k_1 = kf->A[1][0] * kf->xh[0][0] + kf->A[1][1] * kf->xh[1][0] + kf->B[1][0] * kf->u;

    float M[2][2];

    M[0][0] = kf->A[0][0]*kf->P[0][0] +
            kf->A[0][1]*kf->P[1][0];

    M[0][1] = kf->A[0][0]*kf->P[0][1] +
            kf->A[0][1]*kf->P[1][1];

    M[1][0] = kf->A[1][0]*kf->P[0][0] +
            kf->A[1][1]*kf->P[1][0];

    M[1][1] = kf->A[1][0]*kf->P[0][1] +
            kf->A[1][1]*kf->P[1][1];

    kf->P_aux[0][0] =
        M[0][0]*kf->A[0][0] +
        M[0][1]*kf->A[0][1] +
        kf->Q[0][0];

    kf->P_aux[0][1] =
        M[0][0]*kf->A[1][0] +
        M[0][1]*kf->A[1][1] +
        kf->Q[0][1];

    kf->P_aux[1][0] =
        M[1][0]*kf->A[0][0] +
        M[1][1]*kf->A[0][1] +
        kf->Q[1][0];

    kf->P_aux[1][1] =
        M[1][0]*kf->A[1][0] +
        M[1][1]*kf->A[1][1] +
        kf->Q[1][1];

    float y_hat;
    float innovation;

    y_hat = kf->C[0][0]*x1_k_1 +
        kf->C[0][1]*x2_k_1;

    innovation = current_meas - y_hat;
    float S;

    S = kf->P_aux[0][0] + kf->R_measure;

    kf->K[0][0] = kf->P_aux[0][0] / S;
    kf->K[1][0] = kf->P_aux[1][0] / S;

    kf->xh[0][0] = x1_k_1 +
               kf->K[0][0]*innovation;

    kf->xh[1][0] = x2_k_1 +
                kf->K[1][0]*innovation;

    float IKC[2][2];

    IKC[0][0] = 1.0f - kf->K[0][0];
    IKC[0][1] = 0.0f;

    IKC[1][0] = -kf->K[1][0];
    IKC[1][1] = 1.0f;

    kf->P[0][0] =
        IKC[0][0]*kf->P_aux[0][0] +
        IKC[0][1]*kf->P_aux[1][0];

    kf->P[0][1] =
        IKC[0][0]*kf->P_aux[0][1] +
        IKC[0][1]*kf->P_aux[1][1];

    kf->P[1][0] =
        IKC[1][0]*kf->P_aux[0][0] +
        IKC[1][1]*kf->P_aux[1][0];

    kf->P[1][1] =
        IKC[1][0]*kf->P_aux[0][1] +
        IKC[1][1]*kf->P_aux[1][1];

    return kf->xh[0][0];
}
