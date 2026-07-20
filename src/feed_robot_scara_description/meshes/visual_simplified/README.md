# Simplified visual meshes

These meshes were downloaded from the private GitHub repository
`Luckyboy-wz/feed_robot_ws_STL` at commit
`b2d837ab69d26668df1ed84f5114b2fa83d5eda0` on 2026-07-16. This commit
corrected the source-coordinate Z offset in the simplified lower Z slider,
link 1, link 2, and end-effector meshes.

The original high-resolution meshes remain in `../visual/`. The robot Xacro
files reference this simplified directory as of 2026-07-16. Existing mesh
origins, scales, joint origins, and other kinematic parameters were preserved.
