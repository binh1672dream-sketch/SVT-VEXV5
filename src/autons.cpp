#include "vex.h"

// ---------------------------------------------------------------------------
// Hằng số PID
//   constants:       (maxVoltage, kP, kI, kD, startI)
//   exit conditions: (settle_error, settle_time, timeout)
// ---------------------------------------------------------------------------
void default_constants() {
  chassis.set_drive_constants(10, 1.1, 0, 14, 0);    // Tune lần 2: kP 1.5 -> 1.1 giảm tốc sớm hơn (lần 1: kD 10 -> 14)
  chassis.set_heading_constants(6, .4, 0, 3, 0);     // Giữ hướng khi đi thẳng. Tune lần 4: kD 1 -> 3 giảm lắc
  chassis.set_turn_constants(12, .4, .03, 3, 15);
  chassis.set_swing_constants(12, .3, .001, 2, 15);
  chassis.set_drive_exit_conditions(0.5, 300, 5000);  // Tune lần 1: sai số cho phép 1.5 -> 0.5 in
  chassis.set_turn_exit_conditions(1, 300, 3000);
  chassis.set_swing_exit_conditions(1, 300, 3000);
  chassis.drive_slew = 0.4;                           // Tune lần 4: 0.3 -> 0.4 V mỗi 10 ms (lần 3: 0.5 -> 0.3)
}

void odom_constants() {
  default_constants();
  chassis.heading_max_voltage = 10;
  chassis.drive_max_voltage = 8;
  chassis.drive_settle_error = 3;
  chassis.boomerang_lead = .5;
  chassis.drive_min_voltage = 0;
}

// Hằng số dùng chung cho swing_test và full_test
void match_constants() {
  chassis.set_turn_exit_conditions(1, 300, 1000);
  chassis.set_drive_exit_conditions(1.5, 800, 1000);
  chassis.set_heading_constants(6, .4, 0, 1, 0);
  chassis.set_drive_constants(12, 1.5, 0, 10, 0);
  chassis.set_turn_constants(10, .3, .0323, 2, 10);
}

// ---------------------------------------------------------------------------
// Bài kiểm tra
// ---------------------------------------------------------------------------
// In kết quả lên Brain để so với mục tiêu khi tune PID
void print_result(const char *label, double target) {
  double traveled = (chassis.get_left_position_in() + chassis.get_right_position_in()) / 2.0;
  Brain.Screen.clearScreen();
  Brain.Screen.printAt(5, 20, false, "%s", label);
  Brain.Screen.printAt(5, 40, "Muc tieu: %.2f in", target);
  Brain.Screen.printAt(5, 60, "Thuc te:  %.2f in", traveled);
  Brain.Screen.printAt(5, 80, "Goc:      %.2f deg", chassis.get_absolute_heading());
}

// Kiểm tra chiều cảm biến: motor KHÔNG chạy, đẩy robot bằng tay rồi xem số
//   Đẩy robot TIẾN  -> Trai và Phai phải TĂNG (số dương)
//   Xoay robot sang PHẢI (theo chiều kim đồng hồ) -> Goc phải TĂNG
void sensor_check() {
  chassis.DriveL.setPosition(0, deg);
  chassis.DriveR.setPosition(0, deg);
  chassis.DriveL.stop(coast);
  chassis.DriveR.stop(coast);
  while (true) {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5, 20, false, "KIEM TRA CAM BIEN");
    Brain.Screen.printAt(5, 50, "Trai: %.2f in", chassis.get_left_position_in());
    Brain.Screen.printAt(5, 75, "Phai: %.2f in", chassis.get_right_position_in());
    Brain.Screen.printAt(5, 100, "Goc:  %.2f deg", chassis.get_absolute_heading());
    wait(50, msec);
  }
}

// Đi thẳng 1 tấm thảm (24 in = 61 cm), dừng 2 giây, rồi lùi về
void drive_test() {
  chassis.drive_distance(24);
  print_result("Di toi 1 tam tham", 24);
  wait(2000, msec);
  chassis.drive_distance(-24);
  print_result("Lui ve", 0);
}

void turn_test() {
  chassis.turn_to_angle(90);
  print_result("Quay 90", 90);
  wait(2000, msec);
  chassis.turn_to_angle(180);
  print_result("Quay 180", 180);
  wait(2000, msec);
  chassis.turn_to_angle(0);
  print_result("Quay ve 0", 0);
}

void odom_test() {
  chassis.set_coordinates(0, 0, 0);
  while (true) {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5, 20, "X: %f", chassis.get_X_position());
    Brain.Screen.printAt(5, 40, "Y: %f", chassis.get_Y_position());
    Brain.Screen.printAt(5, 60, "Heading: %f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5, 80, "ForwardTracker: %f", chassis.get_ForwardTracker_position());
    Brain.Screen.printAt(5, 100, "SidewaysTracker: %f", chassis.get_SidewaysTracker_position());
    task::sleep(20);
  }
}

void tank_odom_test() {
  odom_constants();
  chassis.set_coordinates(0, 0, 0);
  chassis.turn_to_point(24, 24);
  chassis.drive_to_point(24, 24);
  chassis.drive_to_point(0, 0);
  chassis.turn_to_angle(0);
}

// ---------------------------------------------------------------------------
// Auton thi đấu
// ---------------------------------------------------------------------------
void swing_test() {
  Cascade.spinFor(reverse, 300, deg, 90, velocityUnits::pct, false);
  match_constants();

  // Lượt 1
  chassis.drive_distance(-10, 0, 8, 6);
  chassis.turn_to_angle(90, 8);
  chassis.drive_distance(-6, 90, 8, 6);
  Cascade.spinFor(fwd, 310, deg, 90);
  Clamp.set(true);
  wait(100, msec);
  chassis.drive_distance(7, 90, 8, 6);
  chassis.turn_to_angle(40, 8);
  chassis.drive_distance(-20, 40, 5, 6, 1, 2700, 2800);

  // Lượt 2
  Cascade.spinFor(reverse, 500, deg, 90, velocityUnits::pct, false);
  chassis.turn_to_angle(180, 8);
  chassis.drive_distance(-13, 180, 6, 6);
  Cascade.spinFor(fwd, 400, deg, 90);
  Clamp.set(true);
  wait(100, msec);
  Cascade.spinFor(fwd, 450, deg, 90, velocityUnits::pct, false);
  chassis.drive_distance(7, 180, 8, 6);
  chassis.turn_to_angle(130, 8);
  Clamp.set(true);
  chassis.drive_distance(-20, 130, 4, 6, 1, 2400, 2500);

  // Lượt 3
  Cascade.spinFor(reverse, 900, deg, 90, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-15, 270, 6, 6, 1, 800, 1000);
  Cascade.spinFor(fwd, 500, deg, 90);
  Clamp.set(true);
  wait(100, msec);
  Cascade.spinFor(fwd, 450, deg, 90, velocityUnits::pct, false);
}

// Chạy nền: tự kẹp khi cảm biến thấy vật < 120 mm, sẵn sàng lại khi > 200 mm
int autoClampTask() {
  bool clampReady = true;
  while (true) {
    double distance = ClampSensor.objectDistance(mm);
    if (!clampReady && distance > 200) {
      clampReady = true;
    }
    if (clampReady && distance < 120) {
      Clamp.set(false);
      clampReady = false;
    }
    task::sleep(20);
  }
  return 0;
}

void full_test() {
  task backgroundClamp(autoClampTask);
  match_constants();

  // Mở đầu
  chassis.drive_distance(-10, 0, 8, 6);
  Cascade.spinFor(reverse, 300, deg, 90, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-7.5, 270, 6, 6);
  Cascade.spinFor(fwd, 310, deg, 90);
  Clamp.set(true);
  wait(300, msec);

  // Lượt 1
  chassis.drive_distance(15.15, 270, 7, 6, 1, 900, 1100);
  chassis.turn_to_angle(180, 8);
  Clamp.set(true);
  chassis.drive_distance(-9, 180, 8, 6);
  chassis.drive_distance(7.7, 180, 8, 6);
  Cascade.spinFor(reverse, 400, deg, 120, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-17.5, 270, 7, 6, 1, 1000, 1200);
  wait(100, msec);
  Cascade.spinFor(fwd, 250, deg, 70);
  Clamp.set(true);
  wait(100, msec);
  Cascade.spinFor(fwd, 200, deg, 70, velocityUnits::pct, false);

  // Lượt 2
  chassis.drive_distance(15.15, 270, 7, 6, 1, 900, 1100);
  chassis.turn_to_angle(180, 8);
  Clamp.set(true);
  chassis.drive_distance(-9, 180, 8, 6);
  chassis.drive_distance(7.7, 180, 8, 6);
  Cascade.spinFor(reverse, 600, deg, 120, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-17.5, 270, 7, 6, 1, 1000, 1200);
  wait(100, msec);
  Cascade.spinFor(fwd, 350, deg, 70);
  Clamp.set(true);
  wait(100, msec);
  Cascade.spinFor(fwd, 300, deg, 70, velocityUnits::pct, false);

  // Lượt 3
  chassis.drive_distance(15.15, 270, 7, 6, 1, 900, 1100);
  chassis.turn_to_angle(180, 8);
  Clamp.set(true);
  chassis.drive_distance(-9, 180, 8, 6);
  chassis.drive_distance(7.7, 180, 8, 6);
  Cascade.spinFor(reverse, 900, deg, 120, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-17.5, 270, 7, 6, 1, 1000, 1200);
  wait(100, msec);
  Cascade.spinFor(fwd, 300, deg, 70);
  Clamp.set(true);
  wait(100, msec);
  Cascade.spinFor(fwd, 600, deg, 70, velocityUnits::pct, false);

  // Lượt 4
  chassis.drive_distance(15.15, 270, 7, 6, 1, 900, 1100);
  chassis.turn_to_angle(180, 8);
  Clamp.set(true);
  chassis.drive_distance(-9.5, 180, 8, 6);
  chassis.drive_distance(7.7, 180, 8, 6);
  Cascade.spinFor(reverse, 1200, deg, 120, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-17.9, 270, 4, 6, 1, 1900, 2100);
  wait(100, msec);
  Cascade.spinFor(fwd, 650, deg, 90);
  Clamp.set(true);
  wait(100, msec);
  Cascade.spinFor(fwd, 550, deg, 90, velocityUnits::pct, false);

  // Lượt 5
  chassis.drive_distance(15.15, 270, 7, 6, 1, 900, 1100);
  chassis.turn_to_angle(180, 8);
  Clamp.set(true);
  chassis.drive_distance(-9.5, 180, 8, 6);
  chassis.drive_distance(7.7, 180, 8, 6);
  Cascade.spinFor(reverse, 1600, deg, 120, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8);
  chassis.drive_distance(-19.5, 270, 4, 6, 1, 2200, 2400);
  wait(100, msec);
  Cascade.spinFor(fwd, 650, deg, 60);
  Clamp.set(true);
  wait(200, msec);
  Cascade.spinFor(fwd, 800, deg, 90, velocityUnits::pct, false);

  // Lượt 6
  chassis.drive_distance(15.3, 270, 7, 6, 1, 900, 1100);
  chassis.turn_to_angle(180, 8);
  Clamp.set(true);
  chassis.drive_distance(-9.5, 180, 4, 6);
  chassis.drive_distance(5, 180, 8, 6);

  // Kết thúc
  chassis.turn_to_angle(310, 8);
  chassis.drive_distance(-23, 310, 6, 6, 1, 1600, 1800);
  chassis.turn_to_angle(110, 8);
  chassis.drive_distance(17, 110, 9, 6, 1, 1000, 1200);
  chassis.turn_to_angle(360, 8);
  chassis.drive_distance(32, 360, 8, 6, 1, 2000, 2200);
  Cascade.spinFor(reverse, 700, deg, 90, velocityUnits::pct, false);
  chassis.drive_distance(-37, 360, 5, 6, 1, 1900, 2000);
  Cascade.spinFor(fwd, 310, deg, 90);
  Clamp.set(true);
}
