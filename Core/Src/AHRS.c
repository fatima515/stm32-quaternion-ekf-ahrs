/*
 * AHRS.C
 *
 *  Created on: Jul 24, 2026
 *      Author: user
 */
#include "AHRS.h"
#include <string.h>
/*==========================================================
                    AHRS INITIALIZATION
==========================================================*/
/* Matrix Functions */

static void Matrix3x3_Inverse(float A[3][3],
                       float Inv[3][3]);

void AHRS_Init(AHRS_t *ekf) //creates ekf
{
    uint8_t i;
    uint8_t j;

    /* Initial Quaternion */

    ekf->q[0] = 1.0f;
    ekf->q[1] = 0.0f;
    ekf->q[2] = 0.0f;
    ekf->q[3] = 0.0f;
//initially no rotation

    /* Initialize Matrices */

    for(i=0;i<STATE_SIZE;i++)
    {
        for(j=0;j<STATE_SIZE;j++)
        {
            ekf->P[i][j] = 0.0f;
            ekf->Q[i][j] = 0.0f;
            ekf->F[i][j] = 0.0f;
        }
    }


    for(i=0;i<MEASUREMENT_SIZE;i++)
    {
        for(j=0;j<STATE_SIZE;j++)
        {
            ekf->H[i][j]=0.0f;
            ekf->K[i][j]=0.0f;
        }
    }
    /* Initial Covariance("How confident am I that my current quaternion is correct?") */

    ekf->P[0][0] = 0.01f;
    ekf->P[1][1] = 0.01f;
    ekf->P[2][2] = 0.01f;
    ekf->P[3][3] = 0.01f;

    /* Process Noise */

    float sigma = 0.5f * 0.0174533f;

    ekf->Q[0][0] = sigma * sigma * 0.005 * 0.005;  //sigma*sigma*dt*dt so each diagnal becomes gyro noise² × time²
    ekf->Q[1][1] = sigma * sigma * 0.005 * 0.005;
    ekf->Q[2][2] = sigma * sigma * 0.005 * 0.005;
    ekf->Q[3][3] = sigma * sigma * 0.005 * 0.005;

    /* Accelerometer Noise r->accelometer noise */

    ekf->R[0][0] = 0.05f;
    ekf->R[1][1] = 0.05f;
    ekf->R[2][2] = 0.05f;
}
/*==========================================================
                QUATERNION NORMALIZATION
==========================================================*/

void Quaternion_Normalize(float q[4])  //measures its current length and rescales it back to exactly 1.
{   //(Without this step, the quaternion would gradually stop representing a valid rotation, and your roll, pitch, and yaw estimates would become incorrect.)
    float norm;

    norm = sqrtf(
            q[0]*q[0] +
            q[1]*q[1] +
            q[2]*q[2] +
            q[3]*q[3]);

    if(norm == 0.0f)
        return;

    q[0] /= norm;
    q[1] /= norm;
    q[2] /= norm;
    q[3] /= norm;
}
/*==========================================================
                QUATERNION TO EULER
==========================================================*/

void Quaternion_ToEuler(float q[4],
                        float *roll,
                        float *pitch,
                        float *yaw)  //convert quaternion to roll pitch yaw
{
    float sinr;
    float cosr;

    float sinp;

    float siny;
    float cosy;

    sinr = 2.0f*(q[0]*q[1] + q[2]*q[3]);
    cosr = 1.0f - 2.0f*(q[1]*q[1] + q[2]*q[2]);

    *roll = atan2f(sinr,cosr);  //roll eq

    sinp = 2.0f*(q[0]*q[2]-q[3]*q[1]);

    if(fabsf(sinp)>=1.0f)
    {
        if(sinp>0)
            *pitch = M_PI/2.0f;
        else
            *pitch = -M_PI/2.0f;
    }
    else
    {
        *pitch = asinf(sinp); //pitch eq
    }

    siny = 2.0f*(q[0]*q[3]+q[1]*q[2]);

    cosy = 1.0f-2.0f*(q[2]*q[2]+q[3]*q[3]);

    *yaw = atan2f(siny,cosy);  //yaw eq

    *roll *= 57.2957795f;  //conv to  degrees
    *pitch *= 57.2957795f;
    *yaw *= 57.2957795f;
}
/*==========================================================
                    GET EULER ANGLES
==========================================================*/

void AHRS_GetEuler(AHRS_t *ekf,
                   float *roll,
                   float *pitch,
                   float *yaw)
{
    Quaternion_ToEuler(ekf->q,
                       roll,
                       pitch,
                       yaw);
}



void Matrix4x4_Multiply(float A[4][4],
                        float B[4][4],
                        float C[4][4])
{
    arm_matrix_instance_f32 matA;
    arm_matrix_instance_f32 matB;
    arm_matrix_instance_f32 matC;

    arm_mat_init_f32(&matA,4,4,(float *)A);
    arm_mat_init_f32(&matB,4,4,(float *)B);
    arm_mat_init_f32(&matC,4,4,(float *)C);

    arm_mat_mult_f32(&matA,&matB,&matC);
}

void Matrix4x4_Transpose(float A[4][4],
                         float AT[4][4])
{
    arm_matrix_instance_f32 matA;
    arm_matrix_instance_f32 matAT;

    arm_mat_init_f32(&matA,4,4,(float *)A);
    arm_mat_init_f32(&matAT,4,4,(float *)AT);

    arm_mat_trans_f32(&matA,&matAT);
}

void Build_F(AHRS_t *ekf,
             float gx,
             float gy,
             float gz,
             float dt)
{
    float h = 0.5f * dt;

    ekf->F[0][0]=1.0f; //state transition matrix
    ekf->F[0][1]=-h*gx;
    ekf->F[0][2]=-h*gy;
    ekf->F[0][3]=-h*gz;

    ekf->F[1][0]= h*gx;
    ekf->F[1][1]=1.0f;
    ekf->F[1][2]= h*gz;
    ekf->F[1][3]=-h*gy;

    ekf->F[2][0]= h*gy;
    ekf->F[2][1]=-h*gz;
    ekf->F[2][2]=1.0f;
    ekf->F[2][3]= h*gx;

    ekf->F[3][0]= h*gz;
    ekf->F[3][1]= h*gy;
    ekf->F[3][2]=-h*gx;
    ekf->F[3][3]=1.0f;
}
void AHRS_Predict(AHRS_t *ekf,
                  float gx,
                  float gy,
                  float gz,
                  float dt)
{
    float q0,q1,q2,q3;

    float FP[4][4];
    float FT[4][4];
    float Pnew[4][4];

    uint8_t i,j;

    q0=ekf->q[0];
    q1=ekf->q[1];
    q2=ekf->q[2];
    q3=ekf->q[3];

    /* Quaternion Prediction */

    ekf->q[0]=q0+0.5f*(-gx*q1-gy*q2-gz*q3)*dt;

    ekf->q[1]=q1+0.5f*( gx*q0+gz*q2-gy*q3)*dt;

    ekf->q[2]=q2+0.5f*( gy*q0-gz*q1+gx*q3)*dt;

    ekf->q[3]=q3+0.5f*( gz*q0+gy*q1-gx*q2)*dt;

    Quaternion_Normalize(ekf->q);

    /* Jacobian */

    Build_F(ekf,gx,gy,gz,dt);

    /* Covariance Prediction */

    Matrix4x4_Multiply(ekf->F,
                       ekf->P,
                       FP);

    Matrix4x4_Transpose(ekf->F,
                        FT);

    Matrix4x4_Multiply(FP,
                       FT,
                       Pnew);

    for(i=0;i<4;i++)
    {
        for(j=0;j<4;j++)
        {
            ekf->P[i][j]=Pnew[i][j]+ekf->Q[i][j];
        }
    }
}
/*==========================================================
                PREDICT GRAVITY VECTOR
==========================================================*/

void Predict_Gravity(float q[4], float g[3])
{
    float q0 = q[0];
    float q1 = q[1];
    float q2 = q[2];
    float q3 = q[3];

    g[0] = 2.0f * (q1*q3 - q0*q2);

    g[1] = 2.0f * (q0*q1 + q2*q3);

    g[2] = q0*q0 - q1*q1 - q2*q2 + q3*q3;
}

/*==========================================================
                BUILD JACOBIAN H
==========================================================*/

void Build_H(AHRS_t *ekf)
{
    float q0 = ekf->q[0];
    float q1 = ekf->q[1];
    float q2 = ekf->q[2];
    float q3 = ekf->q[3];

    ekf->H[0][0] = -2.0f*q2;
    ekf->H[0][1] =  2.0f*q3;
    ekf->H[0][2] = -2.0f*q0;
    ekf->H[0][3] =  2.0f*q1;

    ekf->H[1][0] =  2.0f*q1;
    ekf->H[1][1] =  2.0f*q0;
    ekf->H[1][2] =  2.0f*q3;
    ekf->H[1][3] =  2.0f*q2;

    ekf->H[2][0] =  2.0f*q0;
    ekf->H[2][1] = -2.0f*q1;
    ekf->H[2][2] = -2.0f*q2;
    ekf->H[2][3] =  2.0f*q3;
}
//void Matrix4x3_Transpose(float A[4][3],
 //                        float AT[3][4])
//{
  //  arm_matrix_instance_f32 matA;
  //  arm_matrix_instance_f32 matAT;

 //   arm_mat_init_f32(&matA,4,3,(float *)A);
 //   arm_mat_init_f32(&matAT,3,4,(float *)AT);

//    arm_mat_trans_f32(&matA,
//                      &matAT);
//}

void Matrix4x3_Multiply(float A[4][4],
                        float B[4][3],
                        float C[4][3])
{
    arm_matrix_instance_f32 matA;
    arm_matrix_instance_f32 matB;
    arm_matrix_instance_f32 matC;

    arm_mat_init_f32(&matA,4,4,(float *)A);
    arm_mat_init_f32(&matB,4,3,(float *)B);
    arm_mat_init_f32(&matC,4,3,(float *)C);

    arm_mat_mult_f32(&matA,
                     &matB,
                     &matC);
}

void Normalize_Accel(float *ax,
                     float *ay,
                     float *az)
{
    float norm;

    norm = sqrtf((*ax)*(*ax)
               + (*ay)*(*ay)
               + (*az)*(*az));

    if(norm < 0.001f)
    {
        return;
    }
    *ax /= norm;
    *ay /= norm;
    *az /= norm;
}
/*==========================================================
                EKF UPDATE STEP
==========================================================*/

void AHRS_Update(AHRS_t *ekf,
                 float ax,
                 float ay,
                 float az)
{


float g[3];


/* Normalize accelerometer */

Normalize_Accel(&ax,
                &ay,
                &az);



/*
    Predicted gravity

    h(q)

*/

Predict_Gravity(ekf->q,g);



/*
    Innovation

    v = z - h(x)

*/

float innovation[3];


innovation[0]=ax-g[0];

innovation[1]=ay-g[1];

innovation[2]=az-g[2];



/*
    Build measurement Jacobian H

*/

Build_H(ekf);



/*
    Calculate S

    S = HPH^T + R

*/


float HP[3][4];

float HT[4][3];

float S[3][3];


uint8_t i,j,k;



/* HP = H * P */

arm_matrix_instance_f32 H;
arm_matrix_instance_f32 P;
arm_matrix_instance_f32 HPm;

arm_mat_init_f32(&H,
                 3,
                 4,
                 (float *)ekf->H);

arm_mat_init_f32(&P,
                 4,
                 4,
                 (float *)ekf->P);

arm_mat_init_f32(&HPm,
                 3,
                 4,
                 (float *)HP);

arm_mat_mult_f32(&H,
                 &P,
                 &HPm);



/* HT */

arm_matrix_instance_f32 HTm;

arm_mat_init_f32(&HTm,
                 4,
                 3,
                 (float *)HT);

arm_mat_trans_f32(&H,
                  &HTm);



/* S = HPHT + R */

arm_matrix_instance_f32 Sm;
arm_matrix_instance_f32 Rm;

arm_mat_init_f32(&Sm,3,3,(float *)S);
arm_mat_init_f32(&Rm,3,3,(float *)ekf->R);

arm_mat_mult_f32(&HPm,
                 &HTm,
                 &Sm);

arm_mat_add_f32(&Sm,
                &Rm,
                &Sm);

/*
    Inverse of S

*/

float S_inv[3][3];


Matrix3x3_Inverse(S,S_inv);



/*
    Kalman Gain

    K=PHTS^-1

*/


float PHT[4][3];
arm_matrix_instance_f32 PHTm;

arm_mat_init_f32(&PHTm,
                 4,
                 3,
                 (float *)PHT);

arm_mat_mult_f32(&P,
                 &HTm,
                 &PHTm);



arm_matrix_instance_f32 Sinv; //kalman gain
arm_matrix_instance_f32 Km;

arm_mat_init_f32(&Sinv,
                 3,
                 3,
                 (float *)S_inv);

arm_mat_init_f32(&Km,
                 4,
                 3,
                 (float *)ekf->K);

arm_mat_mult_f32(&PHTm,
                 &Sinv,
                 &Km);



/*
    Quaternion correction

    q = q + Kv

*/


for(i=0;i<4;i++)
{

    ekf->q[i]+=

    ekf->K[i][0]*innovation[0]+
    ekf->K[i][1]*innovation[1]+
    ekf->K[i][2]*innovation[2];

}



/*
    Normalize quaternion

*/

Quaternion_Normalize(ekf->q);



/*
    Covariance update

    P = (I - KH)P
*/

float KH[4][4];
float IminusKH[4][4];
float Pnew[4][4];

arm_matrix_instance_f32 KHm;
arm_matrix_instance_f32 IminusKHm;
arm_matrix_instance_f32 Pnewm;

arm_mat_init_f32(&KHm,
                 4,
                 4,
                 (float *)KH);

arm_mat_init_f32(&IminusKHm,
                 4,
                 4,
                 (float *)IminusKH);

arm_mat_init_f32(&Pnewm,
                 4,
                 4,
                 (float *)Pnew);

/* KH = K × H */

arm_mat_mult_f32(&Km,
                 &H,
                 &KHm);

/* I - KH */

for(i=0;i<4;i++)
{
    for(j=0;j<4;j++)
    {
        if(i==j)
            IminusKH[i][j]=1.0f-KH[i][j];
        else
            IminusKH[i][j]=-KH[i][j];
    }
}

/* Pnew = (I-KH) × P */

arm_mat_mult_f32(&IminusKHm,
                 &P,
                 &Pnewm);

/* Copy back */

memcpy(ekf->P,
       Pnew,
       sizeof(Pnew));


}

void Matrix3x3_Inverse(float A[3][3],
                       float Inv[3][3])
{

    float det;


    det =
    A[0][0]*(A[1][1]*A[2][2]-A[1][2]*A[2][1])
   -A[0][1]*(A[1][0]*A[2][2]-A[1][2]*A[2][0])
   +A[0][2]*(A[1][0]*A[2][1]-A[1][1]*A[2][0]);


    if(fabsf(det) < 1e-6f)
    {
        Inv[0][0] = 1.0f;
        Inv[0][1] = 0.0f;
        Inv[0][2] = 0.0f;

        Inv[1][0] = 0.0f;
        Inv[1][1] = 1.0f;
        Inv[1][2] = 0.0f;

        Inv[2][0] = 0.0f;
        Inv[2][1] = 0.0f;
        Inv[2][2] = 1.0f;

        return;
    }



    Inv[0][0]=(A[1][1]*A[2][2]-A[1][2]*A[2][1])/det;

    Inv[0][1]=(A[0][2]*A[2][1]-A[0][1]*A[2][2])/det;

    Inv[0][2]=(A[0][1]*A[1][2]-A[0][2]*A[1][1])/det;



    Inv[1][0]=(A[1][2]*A[2][0]-A[1][0]*A[2][2])/det;

    Inv[1][1]=(A[0][0]*A[2][2]-A[0][2]*A[2][0])/det;

    Inv[1][2]=(A[0][2]*A[1][0]-A[0][0]*A[1][2])/det;



    Inv[2][0]=(A[1][0]*A[2][1]-A[1][1]*A[2][0])/det;

    Inv[2][1]=(A[0][1]*A[2][0]-A[0][0]*A[2][1])/det;

    Inv[2][2]=(A[0][0]*A[1][1]-A[0][1]*A[1][0])/det;

}
