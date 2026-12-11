#include "vex.h"

using namespace vex;

brain Brain;
controller Controller1 = controller(primary);

// Drive (6 motor, cartridge 200 rpm)
motor LeftFront   = motor(PORT17, ratio18_1, false);
motor LeftMiddle  = motor(PORT18, ratio18_1, true);
motor LeftBack    = motor(PORT20, ratio18_1, true);
motor RightFront  = motor(PORT11, ratio18_1, true);
motor RightMiddle = motor(PORT19, ratio18_1, false);
motor RightBack   = motor(PORT12, ratio18_1, false);

// Cascade
motor CascadeMotorA = motor(PORT9, ratio18_1, false);
motor CascadeMotorB = motor(PORT10, ratio18_1, false);
motor CascadeMotorC = motor(PORT21, ratio18_1, true);
motor_group Cascade = motor_group(CascadeMotorA, CascadeMotorB, CascadeMotorC);
motor Toggle    = motor(PORT2, ratio18_1, false);

// Khí nén (3-wire)
digital_out Clamp        = digital_out(Brain.ThreeWirePort.B);
digital_out Transmission = digital_out(Brain.ThreeWirePort.A);
digital_out ToggleSteal  = digital_out(Brain.ThreeWirePort.C);

// Cảm biến
distance ClampSensor = distance(PORT5);  // Cảm biến khoảng cách cho clamp
rotation CascadeRotation = rotation(PORT4, true);
inertial Inertial    = inertial(PORT14);

void vexcodeInit(void) {}
