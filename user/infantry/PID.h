#ifndef PID_H
#define PID_H

#include "stm32f4xx.h"                  // Device header


#define PID_OUT_MAX   10000.0f
#define PID_OUT_STEP  1000.0f           


typedef struct {

    float p;
    float i;
    float d;          /* [新增] 微分项系数（试验用，默认给 0 即原来的 PI） */


    float target;
    float feedback;
    float lastTarget;


    float error;
    float lastError;
    float lastLastError;   /* [新增] 上上拍误差，增量式 D 项用 */


    float output_P;
    float output_I;
    float output;
    float lastOutput;

} PID_TYPE;



void PID_INIT(PID_TYPE *pid, float p, float i, float d);   /* [修改] 增加 d 参数 */
float PID_Increment_CALCULATE(PID_TYPE *pid, float target, float feedback);

#endif
