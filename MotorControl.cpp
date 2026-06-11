#include "MotorControl.h"
#include <iostream>
CurrentController::CurrentController(float p, float i,float pwm_limit, float current_limit){
    Kp=p;
    Ki=i;
    max_pwm=pwm_limit;
    max_current_limt=current_limit;
    integer_sum=0.0f;
}
float CurrentController::update(float target, float measured,float dt){
    if(target>max_current_limt)target= max_current_limt;
    if(target<-max_current_limt)target= -max_current_limt;
    float error= target- measured;
    float p_term= Kp*error;
    integer_sum+=(error*dt);
    if(integer_sum>max_pwm)integer_sum=max_pwm;
    if(integer_sum<-max_pwm)integer_sum=-max_pwm;
    float output=p_term + (Ki* integer_sum);
    if(output>max_pwm)output=max_pwm;
    if(output< 0.0f)output=-0.0f;
    return output;
}

// Implementation of BLDC_six_step communication and control logic
BLDC_six_step::BLDC_six_step(): piloop(1.5f,0.5f,1000.0f,2.0f){
    phaseA=OFF;phaseB=OFF;phaseC=OFF;
}
void BLDC_six_step::runMotor(int hall_sensor,float target_current,float measured_current,float dt){
    float duty_cycle=piloop.update(target_current,measured_current,dt);
    switch(hall_sensor){
        case 1: phaseA=PWM; phaseB=GROUND; phaseC=OFF;break;
        case 2: phaseA=PWM; phaseB=OFF; phaseC=GROUND;break;
        case 3: phaseA=OFF; phaseB=PWM; phaseC=GROUND;break;
        case 4: phaseA=GROUND; phaseB=PWM; phaseC=OFF;break;
        case 5: phaseA=GROUND; phaseB=OFF; phaseC=PWM;break;
        case 6: phaseA=PWM; phaseB=OFF; phaseC=GROUND;break;
        default: phaseA=OFF;phaseB=OFF;phaseC=OFF;duty_cycle=0.0f;break;
    }
    std::cout<<"Hall state :"<<hall_sensor<<"Duty cycle: "<<duty_cycle<<"\n";
}
//Field Oriented Control (FOC) 
#include <cmath>
class FOC_CONTROLLER{
private:
    CurrentController pi_id;
    CurrentController pi_iq;
    float I_alpha, I_beta;
    float I_d, I_q;
    float V_d, V_q;
    float V_alpha, V_beta;
public:
    FOC_CONTROLLER(): pi_iq(1.5f,0.5f,12.0f,5.0f), pi_id(1.5f,0.5f,12.0f,5.0f){}
    void runFOC(float I_a,float I_b,float angle_rad,float target_id,float dt){
        I_alpha = I_a;
        I_beta =(I_a+ 2.0f*I_b)/sqrt(3.0f);
        float cos_theta= cos(angle_rad);
        float sin_theta= sin(angle_rad);
        I_d=(I_alpha*cos_theta)+(I_beta*sin_theta);
        I_q=(I_beta*cos_theta)-(I_alpha*sin_theta);
        V_d=pi_id.update(0.0f,I_d,dt);
        V_q=pi_iq.update(target_id,I_q,dt);
        V_alpha=(V_d*cos_theta)-(V_q*sin_theta);
        V_beta=(V_q*sin_theta)+(V_d*cos_theta);
        generate_SVPWM(V_alpha,V_beta);
    }
private:
    void generate_SVPWM(float v_alpha,float v_beta){}
};
