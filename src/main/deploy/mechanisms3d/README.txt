Mechanism3d assets for AdvantageScope
--------------------------------------
- Drop your .glb/.gltf files in this folder so they deploy with the robot (or sit beside sim logs).
- Topics published from sim (Pose3d[]): Sim/Mechanism3d/Turret, Sim/Mechanism3d/Hood, Sim/Mechanism3d/Intake, Sim/Mechanism3d/Spindexer.
- Anchor positions live in SimConstants.Mechanism3d.*ROOT_* and are relative to the robot origin (+x forward, +z up).
- Match your asset origin to the first joint in each Pose3d[] chain for best alignment.
- Example file names (edit to match your assets): turret.glb, hood.glb, intake.glb, spindexer.glb.
