#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H
class CurrentController
{
private:
    float Kp;
    float Ki;
    float integer_sum;
    float max_pwm;
    float max_current_limt;
public:
    CurrentController(float p, float i, float max_pwm_limt, float current_limt);
    float update(float target, float measured, float dt);
};
class BLDC_six_step{
private:
    CurrentController piloop;
    enum pinstate{ OFF, GROUND , PWM};
    pinstate phaseA,phaseB,phaseC;
public:
    BLDC_six_step();
    void runMotor(int hall_state,float target_current, float measured_current, float dt);
};
#endif