# SVT – Robot VEX V5 đội 86669A (JAR-Template)

## Cách làm việc với user
- Trả lời bằng **tiếng Việt**, ngắn gọn. User hay gõ không dấu.
- Viết code **đơn giản, inline** giống `full_test` / `skill_code`: gọi lệnh thẳng, không thêm hằng số, helper hay class mới.
- Task nền thì bật/tắt bằng **biến bool** (kiểu `autoClampOn = true;`), không start/stop task.
- Comment tiếng Việt, khớp với số trong code.
- Chỉ sửa đúng chỗ user nói. Không chắc thì chọn cách hợp lý rồi nói rõ đã hiểu thế nào. User sửa lại thì revert ngay, đúng như cũ.
- Sửa xong luôn build kiểm tra. Nhắc user **Revert File** nếu tab VS Code có dấu ● (buffer bẩn không tự load bản trên đĩa).
- Git: name `binh`, email `binh1672dream@gmail.com`, remote `svt` = https://github.com/binh1672dream-sketch/SVT-VEXV5.git. Chỉ push khi user cho phép.

## Phần cứng (src/robot-config.cpp)
- Drive tank 6 motor: trái 17, 18, 20 | phải 11, 19, 12. Bánh 2.75 in, tỉ số 2.0 (motor 200 rpm → bánh 400 rpm).
- Inertial: PORT14. ClampSensor (distance): PORT5. CascadeRotation: **PORT4** (reversed).
- Cascade 3 motor: 9, 10, 21 (motor_group `Cascade`). Toggle motor: PORT2.
- 3-wire: Clamp = B, Transmission = A, ToggleSteal = C.
- V5 có 21 cổng, PORT21 hợp lệ.

## Chiều cơ cấu
- Cascade: `reverse` = **nâng**, `fwd` = **hạ**.
- Clamp: `true` = **kẹp**, `false` = **nhả**.
- ToggleSteal: `true` = đẩy ra.
- Heading: 0 = hướng lúc bắt đầu, quay phải = tăng. `turn_to_angle` là góc tuyệt đối.

## JAR-Template đã sửa (src/JAR-Template/drive.cpp)
- Odom ZERO_TRACKER: trung bình encoder 2 bên.
- `drive_distance`: có slew (`drive_slew`), bắt đầu từ điện áp hiện tại, chỉ giới hạn lúc tăng tốc. **Xong lệnh không tắt motor.**
- `turn_to_angle`: có `turn_ks` (1.5 V) để thắng ma sát, **xong thì phanh** (brake).
- Exit: `drive_distance(dist, heading, maxV, headingMaxV, settleErr, settleTime, timeout)`; `turn_to_angle(angle, maxV, settleErr, settleTime, timeout)`. `settleTime = 0` → nối lệnh liền.
- Điện áp thấp (< ~1.5 V) robot không nhúc nhích vì ma sát.

## Auton (src/autons.cpp, src/main.cpp)
- Chọn auton bằng chạm màn hình Brain (10 cái). Auton 9 = `recorded_auton`, Auton 10 = `skill_code`.
- Lái tay: **X** = calibrate gyro + reset CascadeRotation về 0 + chạy `skill_code`. **LEFT** = bật/tắt ghi lái (src/recorder.cpp, in code ra terminal / thẻ SD).
- `pre_auton`: calibrate gyro + `CascadeRotation.setPosition(0)` (cc phải ở dưới khi bật chương trình).
- Task nền dùng trong `skill_code`:
  - `autonClampTask` (bật `autoClampOn`): thấy pin < 170 mm → kẹp + nâng cc 150.
  - `autonClampNoLiftTask` (bật `autoClampNoLiftOn`): thấy pin → kẹp + nâng 30.
  - `cascadeHomeTask` (bật `cascadeHomeOn`): hạ cc về rotation = 0, sai số 10°, tối đa 1 s, robot không chờ.
- `skill_code`: Pin 1–3 → lượt 1–3 (goal 1, heading 180/270) → lượt 4–7 (goal 2, heading 175/325) → kết thúc (quay 180, 270, bật ToggleSteal). Mỗi lượt: lùi gắp pin (auto clamp) → tiến → quay → nâng cc → lùi vào goal → hạ 150 (65%) để ghi → nhả → hạ nốt về 0.
- `Cascade.setTimeout(1000, msec)` ở đầu auton: cc kẹt thì 1 s bỏ qua.

## Build
- Bình thường: nút Build của VEX extension (ra `build/86669A.bin`).
- Từ terminal (PowerShell, ra `build/SVT.elf`, chỉ để kiểm tra lỗi):
  ```
  $g="$env:APPDATA\Code\User\globalStorage\vexrobotics.vexcode"; $sdk=(Get-ChildItem "$g\sdk\cpp\V5" -Directory | Sort-Object Name -Descending | Select-Object -First 1).FullName; $t="$g\tools\cpp\toolchain_win32"; $env:PATH="$t\tools\bin;$t\clang\bin;$t\gcc\bin;$env:PATH"; & "$t\tools\bin\make.exe" "T=$sdk"
  ```
  `T` phải là thư mục gốc SDK (`V5_2024...`), không phải `vexv5`.

## Lỗi hay gặp
- VS Code hiện chữ chồng lên nhau sau khi file bị sửa nhiều → Reload Window (lỗi hiển thị inlay hint).
- Máy mới báo đỏ `vex.h not found` / `chassis undeclared` (clangd) → Build 1 lần, rồi tắt extension clangd và để `C_Cpp.intelliSenseEngine` = default (hoặc chạy `make_compile_commands.ps1` nếu muốn dùng clangd).
