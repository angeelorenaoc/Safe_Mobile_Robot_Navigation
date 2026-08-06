/*
 * kalman_filter.h
 *
 *  Created on: May 27, 2026
 *      Author: angee
 */

#ifndef INC_KALMAN_FILTER_H_
#define INC_KALMAN_FILTER_H_

#include <stdio.h>
#include <stdlib.h>
#include <math.h>

typedef struct {
    float x[2][1]; //Vector de estados con ruido
    float xh[2][1]; //Vector de estados estimados
    float y; //Salida de la planta
    float dt;       // Sesgo del giroscopio
    float R; // Resistencia del motor
    float L; // Inductor
    float Km; //Constante
    float J; //Inercia
    float b; //Viscocidad
    float u;
    float A[2][2];
    float B[2][1];
    float C[2][1];

    float measnoise;  //Ruido en la medicion de corriente (A)
    float modelnoise;   //Incertidumbre del modelo
    float R_measure;  // Ruido de medición
    float Q[2][2];     // Covarianza del ruido
    float P[2][2];
    float P_aux[2][2];
    float K[2][1]; //Ganancia de Kalman

} KalmanFilter_t;


void KalmanFilter_Init(KalmanFilter_t* kf);
float KalmanFilter_Update(KalmanFilter_t* kf,float current_meas,float omega_meas);
void Position_Update(KalmanFilter_t* kf, float acceleration, float dt);
#endif /* INC_KALMAN_FILTER_H_ */
