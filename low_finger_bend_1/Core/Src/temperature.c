#include "temperature.h"
#include "adc.h"

/* tinyekf requires EKF_N and EKF_M to be defined before include */
#define EKF_N 1
#define EKF_M 1
#include "tinyekf.h"

static ekf_t ekf;
static float filtered_val = 0.0f;

void Temperature_Init(void)
{
    /* Initialize EKF with initial covariance */
    float pdiag[EKF_N] = {1.0f};
    ekf_initialize(&ekf, pdiag);
    
    /* Initial state */
    ekf.x[0] = 0.0f; 
}

float Temperature_Update(uint16_t raw_adc)
{
    /* --- EKF PREDICT --- */
    /* State transition model: Constant value, so x_k = x_{k-1} */
    float fx[EKF_N] = { ekf.x[0] };
    float F[EKF_N*EKF_N] = { 1.0f }; /* Jacobian of f(x) */
    float Q[EKF_N*EKF_N] = { 0.1f }; /* Process noise covariance (tune as needed) */
    
    ekf_predict(&ekf, fx, F, Q);
    
    /* --- EKF UPDATE --- */
    /* Measurement model: We measure the state directly, so z_k = x_k */
    float z[EKF_M] = { (float)raw_adc };
    float hx[EKF_M] = { ekf.x[0] };  /* Expected measurement */
    float H[EKF_M*EKF_N] = { 1.0f }; /* Jacobian of h(x) */
    float R[EKF_M*EKF_M] = { 10.0f }; /* Measurement noise covariance (tune as needed) */
    
    ekf_update(&ekf, z, hx, H, R);
    
    filtered_val = ekf.x[0];
    
    /* (Optional) Here you can convert the filtered ADC value to Temperature using NTC formulas */
    return filtered_val;
}

float Temperature_GetFiltered(void)
{
    return filtered_val;
}
