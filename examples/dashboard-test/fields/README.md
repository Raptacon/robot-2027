# Fields

`2026-rebuilt-welded.json` is the 2026 REBUILT field (welded) from WPILib's `fields` library:
[allwpilib](https://github.com/wpilibsuite/allwpilib) at commit
`f25c4b317e99f4b278dbcf7214bf4ecb0b701c06`,
`fields/src/main/native/resources/org/wpilib/fields/frc/`. Its `field-tags` are the official
AprilTag layout, in WPILib 2027's field frame: the origin at the center of the field on the floor,
+X toward the blue alliance wall, +Y to the left facing +X.

It's here because RobotPy 2027 (alpha 8 and beta 1) has no AprilTag field layouts
(`robotpy_apriltag.AprilTagFieldLayout` is gone), and `dashboard_test_topics.py` needs the tags'
places to work out which ones the cameras would see (`SeenTags`).

It's under WPILib's BSD license, copyright FIRST and other WPILib contributors; see
[`LICENSE-WPILib.md`](LICENSE-WPILib.md).
