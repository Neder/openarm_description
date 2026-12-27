# OpenArm desk station

Component `body/desk`: use `type: body` and `product: desk` in a preset.
Reference points: `left_arm_mount_point`, `right_arm_mount_point`, `lifter_camera_mount_point`, `arm_origin`.

An open portal frame of 60 x 60 mm profiles (1520 mm wide, 2060 mm tall, on 75 mm foot bases) behind a 1400 x 800 mm desk whose top is 720 mm above the floor. It carries the Cell's lifter with a 380 mm stroke. `base_link` is on the desk top plane at the rear face of the frame, with +x toward the desk.

The base visual is generated from the dimensions above by [build_base_link_mesh.py](scripts/build_base_link_mesh.py); the desk's side and back panels are approximate. The carriage visual is the Cell's.

Preview it with `ros2 launch openarm_description display_openarm.launch.py component:=body/desk`. The file formats are described in [Components](../../../docs/components.md).
