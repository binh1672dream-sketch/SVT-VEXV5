#include "vex.h"
#include "vex_global.h"


using namespace vex;
competition Competition;

// ---------------------------------------------------------------------------
// Cấu hình chassis (JAR-Template)
// ---------------------------------------------------------------------------
Drive chassis(
  ZERO_TRACKER_ODOM,                             // Tank drive, odom bằng encoder motor (không tracker)

  motor_group(LeftFront, LeftMiddle, LeftBack),  // Motor bên trái
  motor_group(RightFront, RightMiddle, RightBack), // Motor bên phải

  PORT14,  // Cổng inertial
  2.75,    // Đường kính bánh (inch)
  2.0,     // Tỉ số truyền ngoài: 400 rpm bánh / 200 rpm motor
  360,     // Gyro scale

  PORT1, -PORT2, PORT3, -PORT4,  // Holonomic: không dùng
  3, 2.75,                       // Cổng + đường kính forward tracker: không dùng
  5.12,                          // Không dùng nữa: odom đã đổi sang trung bình 2 bên (xem drive.cpp)
  1, -2.75, 5.5                  // Sideways tracker: không dùng
);

int current_auton_selection = 0;
bool auto_started = false;

void calibrate_inertial() {
  Inertial.calibrate();
  while (Inertial.isCalibrating()) {
    wait(20, msec);
  }
  Inertial.setHeading(0, degrees);
}

// ---------------------------------------------------------------------------
// In nhiệt độ trung bình (°C) lên dòng cuối màn hình tay cầm, mỗi 2 giây
//   DT = trung bình 6 motor drive, CS = trung bình 3 motor cascade
//   Dòng 1, 2 để trống cho đồng hồ trận đấu
// ---------------------------------------------------------------------------
int motorTempTask() {
  while (true) {
    double dt = (LeftFront.temperature(celsius) + LeftMiddle.temperature(celsius) +
                 LeftBack.temperature(celsius) + RightFront.temperature(celsius) +
                 RightMiddle.temperature(celsius) + RightBack.temperature(celsius)) / 6.0;
    double cs = (CascadeMotorA.temperature(celsius) + CascadeMotorB.temperature(celsius) +
                 CascadeMotorC.temperature(celsius)) / 3.0;

    Controller1.Screen.setCursor(3, 1);
    Controller1.Screen.print("DT %2d  CS %2d     ", (int)dt, (int)cs);
    wait(2000, msec);
  }
  return 0;
}

// ---------------------------------------------------------------------------
// Trước trận: hiệu chỉnh gyro, chạm màn hình Brain để chọn auton
// ---------------------------------------------------------------------------
void pre_auton() {
  vexcodeInit();
  default_constants();
  calibrate_inertial();
  CascadeRotation.setPosition(0, degrees);   // Vị trí đầu cc = lúc bật chương trình (cc phải đang ở dưới)

  while (!auto_started) {
    Brain.Screen.clearScreen();
    Brain.Screen.printAt(5, 20, "JAR Template v1.2.0");
    Brain.Screen.printAt(5, 40, "Battery Percentage:");
    Brain.Screen.printAt(5, 60, "%d", Brain.Battery.capacity());
    Brain.Screen.printAt(5, 80, "Chassis Heading Reading:");
    Brain.Screen.printAt(5, 100, "%f", chassis.get_absolute_heading());
    Brain.Screen.printAt(5, 120, "Selected Auton:");
    if (current_auton_selection < 10) {
      Brain.Screen.printAt(5, 140, "Auton %d", current_auton_selection + 1);
    }

    if (Brain.Screen.pressing()) {
      while (Brain.Screen.pressing()) {}
      current_auton_selection++;
    } else if (current_auton_selection == 10) {
      current_auton_selection = 0;
    }
    task::sleep(10);
  }
}

// ---------------------------------------------------------------------------
// Tự động
// ---------------------------------------------------------------------------
void autonomous(void) {
  auto_started = true;
  switch (current_auton_selection) {
    case 0: full_test();           break;
    case 1: drive_test();          break;
    case 2: turn_test();           break;
    case 3: swing_test();          break;
    case 4: full_test();           break;
    case 5: odom_test();           break;
    case 6: tank_odom_test();      break;
    case 7: odom_route_1();        break;
    case 8: recorded_auton();      break;
    case 9: skill_code();          break;
  }
}

// ---------------------------------------------------------------------------
// Điều khiển tay
// ---------------------------------------------------------------------------
void usercontrol(void) {
  bool clampReady = true;
  bool transmissionClosed = false;
  bool aWasPressed = false;

  while (true) {
    recorder_update();   // LEFT: bắt đầu / dừng ghi lái -> in code auton (xem recorder.cpp)

    LeftFront.setMaxTorque(127, percent);
    Cascade.setMaxTorque(127, percent);
    Cascade.setVelocity(127, percent);

    // Right: mở kẹp
    if (Controller1.ButtonRight.pressing()) {
      Clamp.set(false);
    }

    // Y: nhả kẹp và hạ cascade
    if (Controller1.ButtonY.pressing()) {
      Cascade.spinFor(fwd, 120, deg, 90);
      Clamp.set(false);
      wait(40, msec);
      Cascade.spinFor(reverse, 200, deg, 90);
    }

    // R1/R2: quay cascade; Down: clamp
    if (Controller1.ButtonR1.pressing()) {
      Cascade.spin(forward, 65, percent);
    } else if (Controller1.ButtonR2.pressing()) {
      Cascade.spin(reverse);
    } else if (Controller1.ButtonDown.pressing()) {
      Clamp.set(true);
    } else if (!Cascade.isSpinning()) {
      Cascade.stop(hold);
    }

    // Tự kẹp khi cảm biến thấy vật < 120 mm, sẵn sàng lại khi > 200 mm
    double distance = ClampSensor.objectDistance(mm);
    if (!clampReady && distance > 200 ) {

      clampReady = true;
    }
    if (clampReady && distance < 100) {
      Clamp.set(true);
      clampReady = false;
    }

    // L1: quay Toggle, L2: quay ngược, không bấm thì dừng
    if (Controller1.ButtonL1.pressing()) {
      Toggle.spin(forward, 100, percent);
    } else if (Controller1.ButtonL2.pressing()) {
      Toggle.spin(reverse, 100, percent);
    } else {
      Toggle.stop();
    }

    // Up: kẹp thủ công
    if (Controller1.ButtonUp.pressing()) {
      Clamp.set(false);
    }

    // A: bấm 1 lần đóng transmission, bấm lần nữa mở
    bool aPressed = Controller1.ButtonA.pressing();
    if (aPressed && !aWasPressed) {
      transmissionClosed = !transmissionClosed;
      Transmission.set(transmissionClosed);
    }
    aWasPressed = aPressed;

    // B: giữ thì đẩy steal ra, thả thì hút vào
    ToggleSteal.set(Controller1.ButtonB.pressing());

    // X: hiệu chỉnh gyro rồi chạy odom_route_1 (tạm thời để thử odom)
    if (Controller1.ButtonX.pressing()) {
      auto_started = true;  // Dừng màn hình chọn auton để không đè lên kết quả test
      calibrate_inertial();
      CascadeRotation.setPosition(0, degrees);   // Vị trí đầu cc = lúc bấm X (cc phải đang ở dưới)
      skill_code();
    }

    // Lái arcade, tốc độ quay giảm còn 80%
    double throttle = Controller1.Axis3.position();
    double turn = Controller1.Axis1.position() * 0.9;
    chassis.drive_with_voltage((throttle + turn) * 0.12, (throttle - turn) * 0.12);

    wait(20, msec);
  }
}

int main() {
  Competition.autonomous(autonomous);
  Competition.drivercontrol(usercontrol);
  task tempDisplay(motorTempTask);
  pre_auton();

  while (true) {
    wait(100, msec);
  }
}
