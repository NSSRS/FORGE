# Camera and IMU mounting-space reference

Saved 2026-12-30 for **SEAM-02 / IMU-01**. The operator will draw the final
bracket. This preserves the requested relative mounting positions and space
from the last Rev B proposal; the previous CNC bracket shape is not selected
for manufacture. Physical mounting and calibration remain future work.

![Proposed part mounting space and interface positions](proposed_part_mounting_space.png)

- [PNG drawing](proposed_part_mounting_space.png)
- [Editable/scalable SVG](proposed_part_mounting_space.svg)
- [Hole coordinates and bounding boxes, in mm](proposed_part_mounting_space.json)
- [Canonical open tasks](../../ARM_LAYER_TODOS.md)

## Design handoff

Use the existing **pla_7_2 arm mounting plate** and main **40 mm OD carbon-fiber
tube** as the mounting area. The requested concept combines the Orbbec Gemini
338Le seam camera and WIT Motion HWT9052-H485 IMU on a two-piece CNC tube clamp,
with connections to the plate's spare holes restraining rotation about the tube.
Final hole occupancy, clamp geometry, material, fasteners and preload remain
to be established for the operator's design.

The drawing uses one original CAD frame: O is on the tube axis at CAD X=0,
Z=0; X runs along the tube, Y away from the work surface, and negative Z
toward the camera/seam. These are proposal coordinates, not measured TF or
sensor extrinsics. The arm rotation axis is a different datum.

| Reference from Rev B | Value in mm unless noted |
| --- | --- |
| Two-piece CNC envelope | 203 X x 179.2 Z x 63 Y |
| Envelope minimum XYZ | (-86, -25, -145.217) |
| Envelope maximum XYZ | (117, 38, 34) |
| Clamp axial band | X=29 to 59; 30 wide |
| Existing plate underside / top | Y=33 / 40 |
| Proposed plate anchor A1 / A2, XYZ | (0, 33, 7) / (44.5477, 33, 25.4523) |
| Camera pad center / pitch | (-30, -8, -130) / 18 degrees |
| IMU pad center | (90, 38, -65) |
| Camera-to-IMU pad-center offset | (+120, +46, +65) |
| Sensors and illustrated local cable envelope | About 403 X x 212 Z x 85 Y |

The dashed box is the extent of the proposed CNC parts, **not a certified
empty mounting volume**. The sensor/cable envelope includes the part envelope
but excludes the downstream harness. Neither number is the robot's complete
motion-clearance requirement. Hole IDs and screw-axis directions are in the
drawing; the JSON preserves their unrounded design coordinates. A1/A2 denote
proposed M4 connections into the new carrier, not verified existing M4 threads.

## Wiring provisions to carry into the new design

The operator confirmed **M12 Ethernet plus M8 power/sync**, with camera cable
outside diameter **5-7 mm**. Both camera routes currently reserve a 10 mm
sleeved envelope and 70 mm bend radius. The IMU route reserves a 6 mm sleeved
envelope and 40 mm radius; its 4 mm jacket estimate is unmeasured.
These radii are design allowances, not verified manufacturer minima.

The local concept reserved M12 plug space of diameter 20 x 60 mm length,
M8 diameter 14 x 45 mm, and IMU diameter 12 x 30 mm. Straight cable lengths
after the plugs were 20 / 15 / 15 mm respectively, with another 25 mm axial
withdrawal and 6 mm radial grip allowance for service. These are provisional
envelopes, not selected connector drawings. Verify the actual overmolds,
connector spacing, IMU port direction, strain relief, clip attachment, driver
access and downstream routing before fixing the bracket outline.

## Resume through the TODO registry

SEAM-02 owns the final shared bracket geometry, camera support/fasteners,
plug access, cable routing, field of view, spatter protection and updated
model clearance. IMU-01 owns rigid sensor mounting, measured XYZ/axis orientation,
bias/tilt validation and versioned extrinsics. The operator's new geometry
needs a fresh robot/arm/cable clearance check; the old concept's sampled
results do not validate a redesigned part. Added payload also needs model
updates and recovery timing review against the existing <=10 s requirement.

No production MJCF, sensor transform, controller or hardware configuration
is changed by this reference. Installation, calibration, seam detection and
feedback-control integration are not complete.
