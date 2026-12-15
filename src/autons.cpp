#include "vex.h"
#include "vex_global.h"

// ---------------------------------------------------------------------------
// Hằng số PID
//   constants:       (maxVoltage, kP, kI, kD, startI)
//   exit conditions: (settle_error, settle_time, timeout)
// ---------------------------------------------------------------------------
void default_constants() {
  chassis.set_drive_constants(10, 1.1, 0, 11, 0);    // Tune lần 5: kD 14 -> 11 bớt rung lúc dừng (lần 2: kP 1.5 -> 1.1)
  chassis.set_heading_constants(6, .4, 0, 3, 0);     // Giữ hướng khi đi thẳng. Tune lần 4: kD 1 -> 3 giảm lắc
  chassis.set_turn_constants(8, .3, 0, 3.03, 0);     // Quay: tối đa 8V, kP .3, kD 3.03
  chassis.turn_ks = 1.5;                              // Quay: ngoài vùng 1° luôn đẩy >= 1.5V để không đứng khựng vì ma sát
  chassis.set_swing_constants(12, .3, .001, 2, 15);
  chassis.set_drive_exit_conditions(0.5, 300, 5000);  // Tune lần 1: sai số cho phép 1.5 -> 0.5 in
  chassis.set_turn_exit_conditions(1, 100, 2000);     // Quay: lệch < 1° trong 100 ms là xong
  chassis.set_swing_exit_conditions(1, 300, 3000);
  chassis.drive_slew = 0.4;                           // Tune lần 4: 0.3 -> 0.4 V mỗi 10 ms (lần 3: 0.5 -> 0.3)
}

void odom_constants() {
  default_constants();
  chassis.heading_max_voltage = 10;
  chassis.drive_max_voltage = 8;
  chassis.drive_settle_error = 1.5;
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

// Đi thẳng 2 tấm thảm (48 in = 122 cm), dừng 2 giây, rồi lùi về
void drive_test() {
  chassis.drive_distance(48);
  print_result("Di toi 2 tam tham", 48);
  wait(2000, msec);
  chassis.drive_distance(-48);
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

// In vị trí odom lên Brain để so với điểm mục tiêu
void print_odom(const char *label, double target_x, double target_y) {
  Brain.Screen.clearScreen();
  Brain.Screen.printAt(5, 20, false, "%s", label);
  Brain.Screen.printAt(5, 45, "Muc tieu: X %.1f  Y %.1f", target_x, target_y);
  Brain.Screen.printAt(5, 70, "Odom:     X %.1f  Y %.1f", chassis.get_X_position(), chassis.get_Y_position());
  Brain.Screen.printAt(5, 95, "Goc:      %.1f deg", chassis.get_absolute_heading());
}

void stop_drive() {
  chassis.DriveL.stop(brake);
  chassis.DriveR.stop(brake);
}

// Odom chạy liền mạch: đi thẳng 2 tấm thảm -> quay mặt về điểm xuất phát -> đi về -> quay lại 0°
// Tọa độ (inch): xuất phát (0, 0) mặt hướng +Y, đích (0, 48)
//
// Cách nối lệnh (chaining) cho mượt:
//   drive_to_point(x, y, minV, maxV, headingMaxV, settleErr, settleTime, timeout)
//   - Bước giữa đường: settleTime = 0 -> vừa tới gần là chuyển lệnh ngay, không đứng chờ
//   - minV > 0 -> đi XUYÊN qua điểm mà không giảm tốc về 0 (dùng cho điểm trung gian)
//   - Bước cuối: dùng lệnh thường để dừng chính xác
void odom_drive_test() {
  odom_constants();
  chassis.set_coordinates(0, 0, 0);

  // 1. Đi xuyên qua điểm giữa (0, 24) giữ tối thiểu 5V, rồi tới (0, 48) và chuyển lệnh ngay
  chassis.drive_to_point(0, 24, 5, 8, 10, 4, 0, 3000);
  chassis.drive_to_point(0, 48, 0, 8, 10, 2, 0, 3000);

  // 2. Quay mặt về điểm xuất phát
  chassis.turn_to_point(0, 0);

  // 3. Đi về: xuyên qua (0, 24) rồi dừng chính xác ở (0, 0)
  chassis.drive_to_point(0, 24, 5, 8, 10, 4, 0, 3000);
  chassis.drive_to_point(0, 0);

  // 4. Quay lại hướng ban đầu
  chassis.turn_to_angle(0);
  stop_drive();
  print_odom("Ve (0, 0), quay ve 0 deg", 0, 0);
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
  chassis.drive_distance(6, 90, 8, 6);
  chassis.turn_to_angle(40, 8);
  chassis.drive_distance(-10, 40, 6, 4, 1, 0, 1200);
  chassis.drive_distance(-10, 40, 3, 4, 1, 1400, 1500);
  Clamp.set(true);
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
  chassis.drive_distance(-10, 130, 6, 4, 1, 0, 1200);
  chassis.drive_distance(-10, 130, 3, 4, 1, 1400, 1500);
  Clamp.set(true);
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
      Clamp.set(true);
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

bool autoClampOn = false;   // Bật/tắt auto clamp trong auton

// Auto clamp: đang bật mà thấy pin < 120 mm thì kẹp, nhấc cascade 1 tí rồi tự tắt
int autonClampTask() {
  while (true) {
    if (autoClampOn && ClampSensor.objectDistance(mm) < 170) {
      Clamp.set(true);
      Cascade.spinFor(reverse, 150, deg, 90, velocityUnits::pct, false);
      autoClampOn = false;
    }
    task::sleep(20);
  }
  return 0;
}

bool autoClampNoLiftOn = false;   // Bật/tắt auto clamp KHÔNG nâng cc

// Auto clamp không nâng: đang bật mà thấy pin < 170 mm thì chỉ kẹp rồi tự tắt
int autonClampNoLiftTask() {
  while (true) {
    if (autoClampNoLiftOn && ClampSensor.objectDistance(mm) < 170) {
      Clamp.set(true);
      Cascade.spinFor(reverse, 60, deg, 90, velocityUnits::pct, false);
      autoClampNoLiftOn = false;
    }
    task::sleep(20);
  }
  return 0;
}


bool cascadeHomeOn = false;   // Bật = cascade tự hạ về vị trí đầu (rotation cổng 4 = 0), robot không chờ

// Hạ cascade về vị trí đầu theo rotation cổng 4. Gần tới thì chậm lại, tối đa 1 s
int cascadeHomeTask() {
  while (true) {
    if (cascadeHomeOn) {
      float start = CascadeRotation.position(deg);
      int t = 0;
      while (cascadeHomeOn && t < 1000) {
        float pos = CascadeRotation.position(deg);
        if (fabs(pos) < 10 || pos * start < 0) break;   // Tới vị trí đầu (hoặc vừa qua) thì dừng
        Cascade.spin(fwd, fabs(pos) > 60 ? 100 : 30, percent);
        task::sleep(10);
        t += 10;
      }
      Cascade.stop(hold);
      cascadeHomeOn = false;
    }
    task::sleep(20);
  }
  return 0;
}

void odom_route_1() {
  task backgroundClamp(autonClampTask);
  default_constants();
  Cascade.setTimeout(1000, msec);   // Cascade kẹt không tới đích thì sau 1 s bỏ qua, không đứng mãi

  // Pin 1
  ToggleSteal.set(true);
  Cascade.spinFor(reverse, 300, deg, 100, velocityUnits::pct, false);
  chassis.drive_distance(-15, 0, 12, 6, 1, 50, 1200);
  ToggleSteal.set(false);
  chassis.turn_to_angle(90, 8, 1.5, 50, 900);
  chassis.drive_distance(-13, 90, 6, 6, 1, 50, 1000);
  Cascade.spinFor(fwd, 290, deg, 100);
  Clamp.set(false);
  wait(50, msec);

  // Pin 2
  chassis.drive_distance(18, 90, 12, 6, 2, 0, 1000);
  chassis.turn_to_angle(45, 8, 1.5, 50, 700);
  autoClampOn = true;
  chassis.drive_distance(-37, 45, 6, 6, 1, 50, 2000);
  autoClampOn = false;
  //chassis.drive_distance(-17, 45, 6, 6, 1, 100, 2300);
  Cascade.spinFor(reverse, 300, deg, 100, velocityUnits::pct, false);
  chassis.turn_to_angle(180, 8, 1.5, 50, 1100);
  chassis.drive_distance(-24, 180, 12, 6, 1, 50, 1500);
  Cascade.spinFor(fwd, 250, deg, 100);
  Clamp.set(false);
  wait(50, msec);

  // Pin 3
  Cascade.spinFor(fwd, 150, deg, 100, velocityUnits::pct, false);
  chassis.drive_distance(18, 180, 12, 6, 2, 0, 1000);
  chassis.turn_to_angle(135, 8, 1.5, 50, 700);
  autoClampOn = true;
  chassis.drive_distance(-37, 135, 6, 6, 1, 50, 2000);
  autoClampOn = false;
  //chassis.drive_distance(-17, 45, 5, 6, 1, 100, 2300);
  Cascade.spinFor(reverse, 345, deg, 100, velocityUnits::pct, false);
  chassis.turn_to_angle(270, 8, 1.5, 50, 1100);
  chassis.drive_distance(-24, 270, 8, 6, 1, 50, 1500);
  Cascade.spinFor(fwd, 200, deg, 100);
  Clamp.set(false);
}

// Auton 9: dán code in ra từ chế độ ghi lái (nút LEFT) vào đây
void recorded_auton() {
  default_constants();
  Cascade.setTimeout(1000, msec);
  Clamp.set(true);
  ToggleSteal.set(true);
  chassis.drive_distance(-15, 0, 10, 6, 1, 0, 1200);          // Lùi 15 in, nối luôn sang quay
  ToggleSteal.set(false);

  Cascade.spinFor(reverse, 400, deg, 90, velocityUnits::pct, false);  // Nâng cc
  chassis.turn_to_angle(270, 8, 2, 0, 900);                   // Quay về 270, lệch < 2° là đi luôn
  chassis.drive_distance(-13, 270, 10, 6, 1, 50, 1200);       // Lùi 13 in, dừng hẳn để hạ + nhả
  Cascade.spinFor(fwd, 400, deg, 90, velocityUnits::pct);     // Hạ cc
  Clamp.set(false);                                           // Nhả
  wait(100, msec);
  chassis.drive_distance(9, 270, 10, 6, 1.5, 0, 900);         // Tiến 9 in, nối luôn sang quay

  chassis.turn_to_angle(220, 8, 2, 0, 800);                   // Quay về 220
  chassis.drive_with_voltage(-10, -10);                       // Lùi 10V, không giữ heading
  wait(1500, msec);                                           // Lùi trong 1.5 s
  chassis.DriveL.stop(brake);
  chassis.DriveR.stop(brake);
  Clamp.set(true);                                            // Kẹp
  wait(100, msec);
  Cascade.spinFor(reverse, 473, deg, 90, velocityUnits::pct, false);  // Vừa quay vừa nâng

  chassis.turn_to_angle(-14, 8, 2, 0, 1200);                  // Quay về -14
  chassis.drive_distance(-14, -14, 10, 6, 1, 50, 1000);       // Lùi 14 in
  Cascade.spinFor(fwd, 420, deg, 90, velocityUnits::pct);     // Hạ cc
  Clamp.set(false);                                           // Nhả

  chassis.drive_distance(7, -14, 10, 6, 1, 0, 500);           // Tiến 7 in, nối luôn sang quay
  chassis.turn_to_angle(70, 8, 2, 0, 800);                    // Quay về 70

  chassis.drive_distance(-33, 70, 10, 6, 1, 0, 1500);         // Lùi 33 in, nối luôn sang quay
  chassis.turn_to_angle(145, 8, 2, 0, 800);                   // Quay về 145
  chassis.drive_distance(-17, 145, 5, 6, 1, 50, 1500);        // Lùi 17 in vào pin
  chassis.DriveR.setTimeout(700, msec);                       // Bánh phải kẹt thì sau 0.7 s bỏ qua
  chassis.DriveL.stop(coast);                                 // Thả trôi 2 bên trước khi swing
  chassis.DriveR.stop(coast);
  chassis.DriveR.spinFor(reverse, 300, deg, 80, velocityUnits::pct);  // Bánh phải lùi
  Clamp.set(true);                                            // Kẹp
  wait(100, msec);                                            // Chờ kẹp đóng
  chassis.DriveR.spinFor(fwd, 300, deg, 80, velocityUnits::pct);  // Bánh phải tiến về chỗ cũ
  chassis.turn_to_angle(20, 8, 2, 0, 800);                    // Quay về 20
  chassis.drive_distance(-14, 20, 10, 6, 1, 50, 1000);        // Lùi 14 in
  Cascade.spinFor(fwd, 420, deg, 90, velocityUnits::pct);     // Hạ cc
  Clamp.set(false);                                           // Nhả
}

// Auton 10: Skill
void skill_code() {
  task backgroundClamp(autonClampTask);                       // Auto clamp có nâng (bật bằng autoClampOn)
  task backgroundClampNoLift(autonClampNoLiftTask);           // Auto clamp không nâng (bật bằng autoClampNoLiftOn)
  task backgroundCascadeHome(cascadeHomeTask);                // Hạ cc về vị trí đầu (bật bằng cascadeHomeOn)
  default_constants();
  Cascade.setTimeout(1000, msec);

  // Pin 1 (đoạn đầu odom_route_1)
  ToggleSteal.set(true);
  Cascade.spinFor(reverse, 300, deg, 100, velocityUnits::pct, false);  // Vừa lùi vừa nâng cc
  chassis.drive_distance(-15, 0, 12, 6, 1, 50, 1200);         // Lùi 15 in
  ToggleSteal.set(false);
  chassis.turn_to_angle(90, 8, 1.5, 50, 900);                 // Quay về 90
  chassis.drive_distance(-13, 90, 6, 6, 1, 50, 1000);         // Lùi 13 in
  Cascade.spinFor(fwd, 220, deg, 100);                        // Hạ 220 để ghi điểm
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Pin 2
  chassis.drive_distance(16, 90, 12, 6, 2, 0, 1000);          // Tiến 18 in, nối luôn sang quay
  chassis.turn_to_angle(45, 8, 1.5, 50, 700);                 // Quay về 45
  autoClampOn = true;                                         // Bật auto clamp (có nâng cc)
  chassis.drive_distance(-34.5, 45, 6, 6, 1, 50, 2000);         // Lùi 37 in vào pin
  autoClampOn = false;
  Cascade.spinFor(reverse, 300, deg, 100, velocityUnits::pct, false);  // Vừa quay vừa nâng cc
  chassis.turn_to_angle(180, 8, 1.5, 50, 1100);               // Quay về 180
  chassis.drive_distance(-24, 180, 12, 6, 1, 50, 1500);       // Lùi 24 in
  Cascade.spinFor(fwd, 180, deg, 100);                        // Hạ 180 để ghi điểm
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Pin 3
  chassis.drive_distance(18, 180, 12, 6, 2, 0, 1000);         // Tiến 18 in, nối luôn sang quay
  chassis.turn_to_angle(135, 8, 1.5, 50, 700);                // Quay về 135
  autoClampOn = true;                                         // Bật auto clamp (có nâng cc)
  chassis.drive_distance(-37, 135, 6, 6, 1, 50, 2000);        // Lùi 37 in vào pin
  autoClampOn = false;
  Cascade.spinFor(reverse, 345, deg, 100, velocityUnits::pct, false);  // Vừa quay vừa nâng cc
  chassis.turn_to_angle(270, 8, 1.5, 50, 1100);               // Quay về 270
  chassis.drive_distance(-24, 270, 8, 6, 1, 50, 1500);        // Lùi 24 in
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Lượt 1: nâng 700
  chassis.drive_distance(32, 270, 12, 6, 1.5, 0, 1800);       // Tiến 32 in, nối luôn sang quay
  chassis.turn_to_angle(180, 8, 2, 0, 900);                   // Quay trái 90 (về 180)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-20, 180, 11, 6, 1, 50, 1200);       // Lùi 19 in vào pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(16, 180, 12, 6, 1.5, 0, 1000);       // Tiến 18 in
  chassis.turn_to_angle(270, 8, 2, 0, 900);                   // Quay phải 90 (về 270)
  Cascade.spinFor(reverse, 700, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng (vừa lùi vừa nâng)
  chassis.drive_distance(-37, 270, 4, 6, 1, 50, 2900);        // Lùi 34 in về goal, 4V
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Lượt 2: nâng 800
  chassis.drive_distance(32, 270, 12, 6, 1.5, 0, 1800);       // Tiến 32 in, nối luôn sang quay
  chassis.turn_to_angle(180, 8, 2, 0, 900);                   // Quay trái 90 (về 180)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-20, 180, 11, 6, 1, 50, 1200);       // Lùi 19 in vào pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(16, 180, 12, 6, 1.5, 0, 1000);       // Tiến 18 in
  chassis.turn_to_angle(270, 8, 2, 0, 900);                   // Quay phải 90 (về 270)
  Cascade.spinFor(reverse, 800, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng (vừa lùi vừa nâng)
  chassis.drive_distance(-37, 270, 4, 6, 1, 50, 2900);        // Lùi 34 in về goal, 4V
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Lượt 3: nâng 1100
  chassis.drive_distance(32, 270, 12, 6, 1.5, 0, 1800);       // Tiến 32 in, nối luôn sang quay
  chassis.turn_to_angle(180, 8, 2, 0, 900);                   // Quay trái 90 (về 180)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-20, 180, 11, 6, 1, 50, 1200);       // Lùi 19 in vào pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(16, 180, 12, 6, 1.5, 0, 1000);       // Tiến 18 in
  chassis.turn_to_angle(270, 8, 2, 0, 900);                   // Quay phải 90 (về 270)
  Cascade.spinFor(reverse, 1100, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng (vừa lùi vừa nâng)
  chassis.drive_distance(-35, 270, 5, 6, 1, 50, 2300);        // Lùi 35 in về goal
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // ===== Goal mới: 4 lượt, vẫn lấy pin ở chỗ cũ =====
  // Lượt 4: nâng 300 (như Pin 1) (lấy pin theo đường cũ 1 lần)
  chassis.drive_distance(34, 270, 12, 6, 1.5, 0, 1800);       // Tiến 34 in ra khỏi goal, nối luôn sang quay
  chassis.turn_to_angle(175, 8, 2, 0, 900);                   // Quay trái 90 (về 175)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-19, 175, 11, 6, 1, 50, 1200);       // Lùi 19 in vào pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(20, 175, 12, 6, 1.5, 0, 1000);       // Tiến 20 in
  chassis.turn_to_angle(325, 8, 2, 0, 1100);                  // Quay phải 140 (về 325)
  Cascade.spinFor(reverse, 300, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng
  chassis.drive_distance(-21, 325, 4, 6, 1, 50, 1300);        // Lùi 21 in vào goal mới, 4V
  Cascade.spinFor(fwd, 200, deg, 65, velocityUnits::pct);     // Hạ 200 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Lượt 5: nâng 350 (như Pin 2) (đi ngược lại về lấy pin)
  chassis.drive_distance(14, 325, 12, 6, 1.5, 0, 900);        // Tiến 14 in ra khỏi goal
  chassis.turn_to_angle(175, 8, 2, 0, 1100);                  // Quay trái 140 (về 175)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-28, 175, 11, 6, 1, 50, 1000);       // Lùi 25 in về chỗ pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(20, 175, 12, 6, 1.5, 0, 1000);       // Tiến 20 in
  chassis.turn_to_angle(325, 8, 2, 0, 1100);                  // Quay phải 140 (về 325)
  Cascade.spinFor(reverse, 350, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng
  chassis.drive_distance(-24, 325, 4, 6, 1, 50, 1300);        // Lùi 21 in vào goal mới, 4V
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Lượt 6: nâng 600 (như lượt 1) (đi ngược lại về lấy pin)
  chassis.drive_distance(14, 325, 12, 6, 1.5, 0, 900);        // Tiến 14 in ra khỏi goal
  chassis.turn_to_angle(175, 8, 2, 0, 1100);                  // Quay trái 140 (về 175)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-30, 175, 11, 6, 1, 50, 1200);       // Lùi 25 in về chỗ pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(20, 175, 12, 6, 1.5, 0, 1000);       // Tiến 20 in
  chassis.turn_to_angle(325, 8, 2, 0, 1100);                  // Quay phải 140 (về 325)
  Cascade.spinFor(reverse, 600, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng
  chassis.drive_distance(-24, 325, 4, 6, 1, 50, 1300);        // Lùi 21 in vào goal mới, 4V
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Lượt 7: nâng 700 (như lượt 2) (đi ngược lại về lấy pin)
  chassis.drive_distance(14, 325, 12, 6, 1.5, 0, 900);        // Tiến 14 in ra khỏi goal
  chassis.turn_to_angle(175, 8, 2, 0, 1100);                  // Quay trái 140 (về 175)
  autoClampNoLiftOn = true;                                   // Bật auto clamp (không nâng cc)
  chassis.drive_distance(-28, 175, 11, 6, 1, 50, 1000);       // Lùi 25 in về chỗ pin, thấy pin là tự kẹp
  autoClampNoLiftOn = false;
  chassis.drive_distance(20, 175, 12, 6, 1.5, 0, 1000);       // Tiến 20 in
  chassis.turn_to_angle(325, 8, 2, 0, 1100);                  // Quay phải 140 (về 325)
  Cascade.spinFor(reverse, 700, deg, 100, velocityUnits::pct, false);  // Quay xong mới nâng
  chassis.drive_distance(-24, 325, 4, 6, 1, 50, 1300);        // Lùi 21 in vào goal mới, 4V
  Cascade.spinFor(fwd, 150, deg, 65, velocityUnits::pct);     // Hạ 150 để ghi điểm, 65% tốc
  Clamp.set(false);                                           // Nhả
  wait(50, msec);
  cascadeHomeOn = true;                                       // Hạ nốt về vị trí đầu (rotation), không chờ

  // Kết thúc: hạ hết cc, ra khỏi goal 2 giống lượt 5-7, rồi bật toggle steal
                          // Chờ cc hạ hết về vị trí đầu
  chassis.drive_distance(14, 325, 12, 6, 1.5, 0, 900);        // Tiến 14 in ra khỏi goal (như lượt 5-7)
  chassis.turn_to_angle(184, 8, 2, 0, 1100);                  // Quay về 180
  chassis.drive_distance(40, 184, 12, 6, 1.5, 0, 1300);       // Tiến 25 in, nối luôn sang quay
  chassis.turn_to_angle(270, 8, 2, 0, 900);                   // Quay phải 90 (180 -> 270)
  ToggleSteal.set(true);                                      // Bật toggle steal
  chassis.drive_distance(5, 270, 10, 6, 1, 50, 800);         // Tiến 10 in
  chassis.drive_distance(-40, 270, 12, 6, 1, 50, 1800);       // Lùi 30 in
}
