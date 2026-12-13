#include "vex.h"
#include <string>
#include <vector>

// ===========================================================================
// GHI LÁI -> CODE AUTON
//   Driver: bấm LEFT để bắt đầu ghi (tay cầm rung 1 lần, hướng hiện tại = 0)
//           bấm LEFT lần nữa để dừng (rung 2 lần)
//   Khi dừng, code auton in ra terminal VS Code, và lưu vào thẻ SD
//   (rec_auton.txt) nếu có thẻ. Copy dán vào recorded_auton() trong autons.cpp.
//
//   Ghi lại:
//     - Đi thẳng  -> chassis.drive_distance(quãng đường, hướng)
//     - Quay      -> chassis.turn_to_angle(góc)
//     - Clamp, ToggleSteal, Transmission bật/tắt
//     - Toggle (L1/L2), Cascade (R1/R2 = spinFor số độ đã quay), macro Y
//
//   Mẹo: lái từng động tác (đi thẳng - dừng - quay - dừng) thì code ra gọn.
//   Vừa đi vừa quay vẫn được: hướng cuối sẽ cho vào drive_distance.
// ===========================================================================

static std::vector<std::string> recLines;   // Các dòng code đã ghi
static bool recording = false;
static bool leftWasPressed = false;
static char buf[120];

// Đoạn lái đang ghi: 0 = không, 1 = đi thẳng, 2 = quay
static int segType = 0;
static float segStartPos = 0;
static int idleTicks = 0;
static float targetHeading = 0;

// Trạng thái cơ cấu lần trước (để biết lúc nào đổi)
static int lastClamp = 0, lastSteal = 0, lastTrans = 0, lastToggle = 0;

// Cascade
static bool casMoving = false;
static float casRest = 0, casLast = 0, casStart = 0;
static int casStillTicks = 0;
static int casIndex = 0;                // Vị trí chèn dòng cascade
static bool chassisMovedDuringCas = false;
static bool skipMechSync = false;       // Sau macro Y: chỉ cập nhật trạng thái, không ghi

static float avg_pos() {
  return (chassis.get_left_position_in() + chassis.get_right_position_in()) / 2.0;
}

static float ang_diff(float a, float b) {
  return fabs(reduce_negative_180_to_180(a - b));
}

static int toggle_state() {
  if (Controller1.ButtonL1.pressing()) return 1;
  if (Controller1.ButtonL2.pressing()) return -1;
  return 0;
}

// Kết thúc đoạn lái đang ghi, thêm dòng drive_distance / turn_to_angle
static void close_segment() {
  float h = round(chassis.get_absolute_heading());
  if (h >= 360) h -= 360;

  if (segType == 1) {
    float dist = avg_pos() - segStartPos;
    if (fabs(dist) >= 0.5) {
      if (ang_diff(h, targetHeading) > 3) targetHeading = h;   // Vừa đi vừa quay
      snprintf(buf, sizeof(buf), "  chassis.drive_distance(%.1f, %.0f);", dist, targetHeading);
      recLines.push_back(buf);
      if (casMoving) chassisMovedDuringCas = true;
    }
  } else if (segType == 2) {
    if (ang_diff(h, targetHeading) >= 2) {
      targetHeading = h;
      snprintf(buf, sizeof(buf), "  chassis.turn_to_angle(%.0f);", targetHeading);
      recLines.push_back(buf);
      if (casMoving) chassisMovedDuringCas = true;
    }
  }
  segType = 0;
  idleTicks = 0;
}

// Cascade dừng: chèn spinFor vào chỗ lúc nó bắt đầu quay
// Robot đứng yên trong lúc đó -> chờ cascade xong; robot có chạy -> không chờ
static void finish_cascade() {
  float d = Cascade.position(deg) - casStart;
  if (fabs(d) >= 5) {
    snprintf(buf, sizeof(buf), "  Cascade.spinFor(%s, %.0f, deg, 90, velocityUnits::pct%s);",
             d > 0 ? "fwd" : "reverse", fabs(d), chassisMovedDuringCas ? ", false" : "");
    recLines.insert(recLines.begin() + casIndex, buf);
  }
  casMoving = false;
  casRest = Cascade.position(deg);
  casLast = casRest;
}

// Cơ cấu đổi trạng thái: chốt đoạn lái trước rồi mới ghi dòng này
static void mech_line(const char* line) {
  close_segment();
  recLines.push_back(line);
}

static void sync_mechs() {
  lastClamp = Clamp.value();
  lastSteal = ToggleSteal.value();
  lastTrans = Transmission.value();
  lastToggle = toggle_state();
  casMoving = false;
  casRest = Cascade.position(deg);
  casLast = casRest;
}

static void recorder_start() {
  recording = true;
  recLines.clear();
  chassis.Gyro.setRotation(0, deg);   // Hướng lúc bắt đầu ghi = 0, giống lúc bắt đầu auton
  targetHeading = 0;
  segType = 0;
  idleTicks = 0;
  sync_mechs();

  // Trạng thái ban đầu của cơ cấu
  recLines.push_back(lastClamp ? "  Clamp.set(true);" : "  Clamp.set(false);");
  recLines.push_back(lastTrans ? "  Transmission.set(true);" : "  Transmission.set(false);");

  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("REC...            ");
  Controller1.rumble(".");
}

static void recorder_stop() {
  close_segment();
  if (casMoving) finish_cascade();
  recording = false;

  std::string out = "void recorded_auton() {\n  default_constants();\n  Cascade.setTimeout(1000, msec);\n";
  for (auto& l : recLines) out += l + "\n";
  out += "}\n";

  // In ra terminal VS Code từng dòng (in chậm để không mất chữ)
  printf("\n\n// ===== CODE AUTON DA GHI =====\n");
  printf("void recorded_auton() {\n  default_constants();\n  Cascade.setTimeout(1000, msec);\n");
  for (auto& l : recLines) {
    printf("%s\n", l.c_str());
    fflush(stdout);
    wait(10, msec);
  }
  printf("}\n// =============================\n\n");
  fflush(stdout);

  // Lưu thẻ SD nếu có
  if (Brain.SDcard.isInserted()) {
    Brain.SDcard.savefile("rec_auton.txt", (uint8_t*)&out[0], out.size());
  }

  Controller1.Screen.setCursor(1, 1);
  Controller1.Screen.print("SAVED %d lines     ", (int)recLines.size());
  Controller1.rumble("..");
}

// Gọi ở đầu mỗi vòng lặp usercontrol
void recorder_update() {
  bool leftPressed = Controller1.ButtonLeft.pressing();
  if (leftPressed && !leftWasPressed) {
    if (!recording) recorder_start();
    else recorder_stop();
  }
  leftWasPressed = leftPressed;
  if (!recording) return;

  // Macro Y (hạ, nhả kẹp, nâng): ghi nguyên macro
  if (Controller1.ButtonY.pressing()) {
    close_segment();
    if (casMoving) finish_cascade();
    recLines.push_back("  Cascade.spinFor(fwd, 120, deg, 90, velocityUnits::pct);");
    recLines.push_back("  Clamp.set(false);");
    recLines.push_back("  wait(40, msec);");
    recLines.push_back("  Cascade.spinFor(reverse, 200, deg, 90, velocityUnits::pct);");
    skipMechSync = true;
    return;
  }
  if (skipMechSync) {
    sync_mechs();
    skipMechSync = false;
  }

  // ----- Lái: xem đang đi thẳng hay quay -----
  float throttle = Controller1.Axis3.position();
  float turn = Controller1.Axis1.position();
  int intent = 0;
  if (fabs(throttle) > 8) intent = 1;
  else if (fabs(turn) > 8) intent = 2;

  if (intent != 0) {
    if (segType != 0 && intent != segType) close_segment();
    if (segType == 0) {
      segType = intent;
      segStartPos = avg_pos();
    }
    idleTicks = 0;
  } else if (segType != 0) {
    idleTicks++;
    if (idleTicks >= 10) close_segment();   // Nhả cần 200 ms (robot đã dừng) thì chốt
  }

  // ----- Cơ cấu -----
  int c = Clamp.value();
  if (c != lastClamp) {
    lastClamp = c;
    mech_line(c ? "  Clamp.set(true);" : "  Clamp.set(false);");
  }
  int s = ToggleSteal.value();
  if (s != lastSteal) {
    lastSteal = s;
    mech_line(s ? "  ToggleSteal.set(true);" : "  ToggleSteal.set(false);");
  }
  int t = Transmission.value();
  if (t != lastTrans) {
    lastTrans = t;
    mech_line(t ? "  Transmission.set(true);" : "  Transmission.set(false);");
  }
  int tg = toggle_state();
  if (tg != lastToggle) {
    lastToggle = tg;
    if (tg == 1)       mech_line("  Toggle.spin(forward, 100, percent);");
    else if (tg == -1) mech_line("  Toggle.spin(reverse, 100, percent);");
    else               mech_line("  Toggle.stop();");
  }

  // ----- Cascade: bắt đầu quay thì nhớ chỗ, dừng 100 ms thì ghi số độ -----
  float cp = Cascade.position(deg);
  if (!casMoving) {
    if (fabs(cp - casRest) > 3) {
      close_segment();
      casMoving = true;
      casStart = casRest;
      casIndex = recLines.size();
      chassisMovedDuringCas = false;
      casStillTicks = 0;
    }
  } else {
    if (fabs(cp - casLast) < 0.5) casStillTicks++;
    else casStillTicks = 0;
    if (casStillTicks >= 5) finish_cascade();
  }
  casLast = cp;
}
