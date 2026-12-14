#pragma once
#include "JAR-Template/drive.h"

class Drive;

extern Drive chassis;

void default_constants();

void sensor_check();
void drive_test();
void turn_test();
void swing_test();
void full_test();
void odom_test();
void tank_odom_test();
void odom_drive_test();
void odom_route_1();
void recorded_auton();
void skill_code();
void recorder_update();