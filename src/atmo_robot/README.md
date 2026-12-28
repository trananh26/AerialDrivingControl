# atmo_robot

Mô hình Gazebo (SDF phân tầng), URDF cho RViz/MATLAB và ArduPilot SITL của robot bay–chạy biến hình.

Hướng dẫn đầy đủ: [doc/atmo_robot.md](../../doc/atmo_robot.md).

## Mô hình

Sinh từ `tools/gen_atmo_model.py` (đừng sửa tay các file trong `models/`, `urdf/`):

| Model | Nội dung |
|---|---|
| `models/atmo_base/` | Cơ khí thuần: thân, 2 tay gập, 4 bánh, 4 cánh, cảm biến (IMU/GPS/baro/mag) |
| `models/atmo/` | `<include>` atmo_base + servo gập và motor bánh |
| `models/atmo_with_ardupilot/` | `<include>` atmo + LiftDrag + ArduPilotPlugin (SITL) |
| `urdf/atmo.urdf` | Chỉ cho TF/RViz/MATLAB — không dùng cho Gazebo/SITL hay bộ điều khiển |
