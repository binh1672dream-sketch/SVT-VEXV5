using namespace vex;

extern brain Brain;
extern controller Controller1;

extern motor LeftFront;
extern motor LeftMiddle;
extern motor LeftBack;
extern motor RightFront;
extern motor RightMiddle;
extern motor RightBack;

extern motor CascadeMotorA;
extern motor CascadeMotorB;
extern motor CascadeMotorC;
extern motor_group Cascade;
extern motor Toggle;

extern digital_out Clamp;
extern digital_out Transmission;
extern digital_out ToggleSteal;

extern distance ClampSensor;
extern rotation CascadeRotation;
extern inertial Inertial;

void vexcodeInit(void);
