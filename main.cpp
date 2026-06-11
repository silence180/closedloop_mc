#include "MotorControl.h"
int main(){
    BLDC_six_step myMotor;
    float dt = 0.001f;
    float measured_current=1.0f;
    myMotor.runMotor(1,2.0f,measured_current,dt);
    myMotor.runMotor(2,2.0f,measured_current,dt);
    return 0;
}