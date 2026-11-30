# FORGE transport packing: case 866045

Selected configuration: supplier case **866045**, with the intact main frame
tilted **42.49 degrees from the case floor**. This is a verified geometric
arrangement, not a qualified shipping package or a proven minimum-angle solution.
Date: 2026-11-30. Model: `NSSRS/FORGE` / `nathan` at `0b9d049802538d04b9afbe33d71bf2cf1cfb0186`.

## Report and one-page overview

- [PDF report](transport/866045/2026-11-30/FORGE_866045_packing_report.pdf)
- [One-page PNG for pasting](transport/866045/2026-11-30/FORGE_866045_one_page.png)
- [Machine-readable geometry and validation](transport/866045/2026-11-30/evidence.json)

![Selected case and packing arrangement](transport/866045/2026-11-30/FORGE_866045_one_page.png)

These three files are the selected, dated documentation deliverables. General
generated reports, intermediate scenes and build output remain outside this change.

## Case and fit

| Parameter | Result |
| --- | --- |
| Supplier case ID | 866045; brand not established |
| Catalog interior, L x W x H | 865 x 595 x 442 mm |
| Catalog exterior | 930 x 660 x 481 mm |
| Catalog empty case mass | 17.95 kg; loaded mass not measured |
| Packed geometry envelope | 827.32 x 555.93 x 404.50 mm |
| Envelope plus 15 mm on every side | 857.32 x 585.93 x 434.50 mm |
| Minimum wall clearance in saved placement | 15.00 mm |
| Minimum inter-module convex distance | 28.28 mm |
| Inter-module penetrations | 0 |
| Frame-plane tilt from floor | 42.49 degrees |

The case is represented by a rectangular usable cavity. Its 15 mm border and
the planned 15 mm part spacing are geometry allowances, not verified impact
cushioning. The remaining envelope budget after the wall allowance is only
7.68 x 9.07 x 7.50 mm. Confirm the actual narrowest interior, corner radii,
taper, wheel/handle intrusions and closed-lid shape before manufacturing foam.
The supplied catalog warns of 20-40 mm dimensional variation.

The catalog gives base/lid depths of 365/86 mm, whose sum is 451 mm rather than
the stated 442 mm total interior. Resolve this with the supplier. With a 365 mm
base and the saved placement, the highest part is 419.50 mm above the inside
floor, extending about 54.50 mm into the lid. Lid sweep was not modeled.

## Disassembly boundary and module boxes

Detach the front, left and right suspension assemblies, keeping each assembled.
Remove the arm together with its base motor and mounting plate. Leave the
triangular frame, mounting shafts and end collars intact. This defines five
transport modules; no frame resizing is included.

The dimensions below are independent oriented enclosing boxes, sorted from
longest to shortest. They are not necessarily aligned with the final case axes.
They cover the included CAD mesh geometry only; unmodeled cables, connectors,
hoses, added electronics and loose hardware require separate space.

| Module | Enclosing box, mm | Box volume, L |
| --- | --- | ---: |
| Main frame | 880.2 x 533.6 x 70.0 | 32.88 |
| Left suspension | 576.0 x 144.5 x 115.0 | 9.57 |
| Right suspension | 576.0 x 144.5 x 115.0 | 9.57 |
| Front suspension | 545.9 x 138.3 x 75.7 | 5.72 |
| Arm + base plate | 427.3 x 304.9 x 154.6 | 20.14 |
| **Sum of individual box volumes** | Not a case dimension | **77.87** |

The individual box-volume sum does not include packing voids. The packed
envelope is 186.04 L; the catalog interior is 227.49 L. Bounding-box overlap
between modules does not imply mesh collision: the arrangement uses open
space within and around the triangular frame.

## Exact placement and angle definition

Case coordinates use one inside floor corner as the origin: X along 865 mm,
Y along 595 mm, and Z upward. This arbitrary convention does not identify the
hinge side. Coordinates below are minimum/maximum mesh coordinates, in mm.

| Module | Minimum X x Y x Z | Maximum X x Y x Z |
| --- | --- | --- |
| Main frame | 15.0 x 15.0 x 15.0 | 811.6 x 554.0 x 408.1 |
| Left suspension | 265.0 x 195.0 x 15.0 | 841.0 x 310.0 x 159.5 |
| Right suspension | 105.0 x 435.0 x 275.0 | 681.0 x 550.0 x 419.5 |
| Front suspension | 55.0 x 25.0 x 15.0 | 193.3 x 570.9 x 90.7 |
| Arm + base plate | 415.0 x 15.0 x 15.0 | 842.3 x 169.6 x 319.9 |

The complete rigid transforms and folded arm state are in `evidence.json`.
The raw packing layout uses an origin shifted 15 mm inward from every case
wall; the module transforms and coordinate table above already include that
shift. Do not add it twice. Frame tilt is `acos(abs(R[2,2]))`, measured between
its plane and the floor. The frame's outward normal points partly downward
in this arrangement; preserve the shown face orientation, not just the angle.
The cross-tube projected heading is 26.64 degrees modulo 180 degrees.

The separate **12.43-degree** result is a horizontal rotation for the flat,
unprotected frame. It is not this packing tilt. Flat yaw-only placement needs
864.74 x 594.82 mm in the 865 x 595 mm cavity, leaving about 0.09 mm minimum
centered wall clearance. Treat that as impractical for transport. A verified
flat two-layer alternative uses a 950 x 590 x 300 mm usable interior with
25 mm perimeter padding and 15 mm layer/box spacing.

## Arm folding and evidence

The arm retains the compact pose previously checked against the saved measured
candidate mapping and mechanical/cable search bounds. These are **model joint
angles, not raw encoder commands**. The saved mapping remains production-
unqualified. This document does not authorize a hardware motion or change
calibration, motor limits or runtime settings.

| Joint | Folded model angle, deg | Search bounds, deg |
| --- | ---: | --- |
| A1 | 57.699 | -178.000 to 178.000 |
| A2 | -34.128 | -50.773 to 83.844 |
| A3 | 32.217 | -22.662 to 51.958 |
| A4 | -131.857 | -268.000 to 268.000 |
| A5 | -11.425 | -13.322 to 198.122 |
| A6 | -155.669 | -178.000 to 178.000 |

The reference-to-fold path was sampled at 624 states (623 intervals, no more
than 0.25 degrees per driven joint per interval). D3 closure passed at every
sample with its 150 mm connection-center spacing preserved. Eligible arm
self-contact checks found no distance below the 2 mm reporting threshold;
2 mm is the reporting cap, not an exact measured minimum for all surfaces.
Two parent-filtered stop pairs were checked separately using mesh triangle
distances and rotational bounds: minimum sampled gaps were 1.030 mm at A2 and
0.378 mm at A3, with every checked interval certified above 0.1 mm.
The validation is geometric and conditional on model alignment and the saved
candidate mapping, not physical proof of the robot's joint limits.

## Foam construction and packing workflow

Recommended fabrication concept: custom PE foam supports or layered removable
cradles, with density and bearing area selected for each module's actual mass.
Pelican identifies PE foam as suitable for heavier objects and describes
custom CNC/waterjet foam and load-dependent cushion selection [2, 3].

1. Measure the real case, including its lid and corners, and dry-fit full-size
   module envelopes before ordering or cutting the final insert.
2. Have the operator mechanically support the arm before torque loss or
   unbolting. Identify/disconnect each module's services and retain fasteners
   in labeled separate bags. No bolt schedule or lifting points are inferred
   from the MJCF.
3. Prototype the shown support surfaces in layers. Use progressively shifted
   cutouts to form the inclined frame cradle; do not assume one 42.5-degree
   wedge alone defines its three-dimensional orientation.
4. Support substantial structural surfaces. Provide clearance around shafts,
   wiring, connectors, linkage rods and other delicate protrusions. Secure
   the upper suspension in a removable supported tray/cradle; it does not
   remain suspended without support as in the geometry illustration.
5. Dry-fit a practical loading/removal sequence and finger access. Lower
   modules first, followed by the supported frame and upper cradle, is a
   starting proposal only: insertion/extraction paths were not simulated.
6. Check closure without forcing the lid and check that parts cannot shift
   into each other. Select cushioning and restraints for the intended travel
   conditions before treating this as a shipping-ready package.

DIY layered foam can be marked and cut with a sharp thin utility/foam knife,
then peeled to depth [4]. For this heavy, angled arrangement, supplier-cut
layers are the preferred concept. No hot-wire process, foam density, adhesive
or impact rating is specified by this study. Search terms: `PE foam custom
case insert`, `layered foam cradle`, `CNC foam insert`.

## Method and limits

- MuJoCo 3.13.0, source CAD per-part mesh vertices, five module groups.
  Merged visual duplicates were omitted; 397 per-part physical geoms were used.
- Each module's enclosing box was computed from mesh geometry. Candidate
  frame orientations and module-box placements were searched numerically,
  then the original meshes were recompiled and collision-checked.
- No inter-module penetrations; minimum reported convex separation 28.28 mm.
  Export/recompile bounding-box discrepancy was below 1e-6 mm.
- Static kinematics only: no settling, drop, vibration, foam compression,
  restraint strength, thermal or hardware-motion simulation. Floating preview
  bodies and placeholder inertias must not be used for load calculations.
- No claim of a global packing optimum or minimum tilt. Dimensions and fit
  must be reassessed if the model, disassembly boundary or attached equipment changes.

## Sources

1. [Pinned FORGE model](https://github.com/NSSRS/FORGE/tree/0b9d049802538d04b9afbe33d71bf2cf1cfb0186/src/robot_description/mujoco),
   [model coordinate/closure guide](ONSHAPE_ARM_PREVIEW.md), and
   [saved measured candidate mapping](measurements/weld/2026-11-24/mapping.json).
2. [Pelican Foam FAQ](https://foam.pelican.com/faq) - material selection and case taper.
3. [Peli custom foam and chassis](https://www.peli.com/eu/en/professional/custom-cases/custom-foam-and-chassis/) - load-dependent support and fabrication.
4. [KCI Kaizen foam FAQ](https://kaizencasesandinserts.com/pages/kaizen-foam-faq) - layered foam cutting.
5. User-supplied hard-case catalog image. Case values are transcribed, not
   independently measured. Pelican references describe general packaging
   practices and do not establish the supplier case's brand or certification.
