# Single-Side Drivetrain --- Cilantro Soil-Loosening Robot

**CAD environment:** SolidWorks 2026 · MMGS (mm, g, s)\
**Status:** Functional conceptual CAD assembly; motion playback tested. Not manufacturing-ready.

## 1. Overview

The drivetrain is designed for a four-wheel agricultural robot that travels alongside a cilantro row. Each side has two wheels driven by one geared DC motor. The rear shaft is driven directly through a coupling, and a chain connects the rear and front sprockets at a nominal 1:1 ratio. The two sides will eventually be independently driven for differential/skid steering.

This folder contains one side only. The chassis, opposite-side drivetrain, soil-loosening mechanism and electrical controls are outside its current scope.

``` text
Motor → Coupling → Rear shaft → Rear wheel
                        │
                  Rear sprocket
                        │
                      Chain
                        │
                  Front sprocket
                        │
                   Front shaft → Front wheel
```

## 2. File structure and bill of materials

  File                           Qty per side Description
  ---------------------------- -------------- -----------------------------------------
  `DT_Single_Side.SLDASM`                   1 Parent drivetrain assembly
  `Drivetrain_Equations.txt`                1 Shared parametric dimensions
  `DT_Wheel.SLDPRT`                         2 Wheels with visual rotation markings
  `DT_Front_Shaft.SLDPRT`                   1 Front axle
  `DT_Rear_Shaft.SLDPRT`                    1 Motor-driven rear axle
  `DT_Bearing.SLDPRT`                       4 Simplified flange bearing housings
  `DT_Sprocket.SLDPRT`                      2 Simplified 18-tooth sprocket envelopes
  `DT_Coupling.SLDPRT`                      1 Motor-to-rear-shaft coupling
  `DT_Motor.SLDPRT`                         1 Geared DC motor placeholder
  `DT_Chain.SLDPRT`                         1 Generated chain path and swept envelope

File names are the intended naming convention; verify the actual saved name of the generated chain component. Quantities refer to CAD instances, not a finalized procurement list.

## 3. Individual component design

  ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
  Component               Nominal dimensions (mm unless noted)                                                  Modelling approach
  ----------------------- ------------------------------------------------------------------------------------- -------------------------------------------------------------------------------
  Wheel                   Ø150 × 45; Ø12 bore                                                                   Annular mid-plane extrusion; split-face stripe for observing rotation

  Front shaft             Ø12 × 180                                                                             Cylindrical blind extrusion

  Rear shaft              Ø12 × 200                                                                             Longer cylindrical extrusion to accommodate coupling

  Bearing                 60 × 35 housing; 20 thick; Ø12 bore                                                   Slot-shaped flange housing, mid-plane extrusion; simplified bore

  Sprocket                Ø60 outer; Ø54.85 pitch; 6 disc thickness; Ø25 hub; 20 total axial length; Ø12 bore   Disc and one-sided hub; construction pitch circle; teeth omitted

  Coupling                Ø30 × 35; Ø12 and Ø8 bores                                                            Cylindrical envelope with opposite-end bores; nominal 15 engagement per shaft

  Motor                   Ø60 × 120 housing; Ø8 × 20 output shaft                                               Single solid placeholder; not a selected commercial motor

  Chain                   9.525 pitch; 12 width × 5 radial thickness envelope                                   Assembly-generated closed path and rectangular swept profile
  ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

The wheel stripe is nominally 7.995 wide × 30 long with a 50 centre offset. It is a visual reference, not a physical tread feature. Bearings omit rolling elements and detailed mounting hardware. Sprockets omit teeth, keyways and retention features. The coupling's nominal 5 mm shaft-end separation is established by assembly positioning; the simplified bores do not represent a detailed commercial coupling.

## 4. Assembly reference geometry

The assembly origin is at the midpoint between the wheel centres, in the wheel centre plane. The intended coordinate convention is X = transverse/axle direction, Y = vertical, Z = travel direction. Confirm the signed directions in the actual assembly before integration.

-   Top Plane: axle height (Y = 0).
-   Right Plane: wheel centre plane (X = 0).
-   Front Plane: longitudinal midpoint (Z = 0).
-   `PL_Front_Axle`, `PL_Rear_Axle`: offset from the Front Plane by half the wheelbase in opposite directions.
-   `AX_Front`, `AX_Rear`: intersections of the corresponding axle planes with the Top Plane.
-   Nominal wheelbase: 300 mm; ground is 75 mm below axle height.

### Axial component arrangement

Viewed from the outside of either wheel toward the robot interior:

``` text
OUTBOARD                                             INBOARD
Wheel | gap | Outer bearing | gap | Sprocket | gap | Inner bearing
 45     10         20          15       20      15         20 mm
```

The stack occupies 145 mm from the outer wheel face. The front shaft extends a further 35 mm; the rear shaft extends a further 55 mm. The rear shaft then connects to the coupling and motor. Both sprocket disc centre planes must align; hubs face inward.

## 5. Assembly mates

Naming convention: `MT_[Location]_[Component]_[Purpose]`. The table describes the intended mate scheme; actual tree labels may differ slightly.

  ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
  Group                                  Mate relationship                                                                                                       Purpose
  -------------------------------------- ----------------------------------------------------------------------------------------------------------------------- ---------------------------------------------------------------------
  01_Wheels                              Wheel bore concentric to axle reference; wheel Right Plane coincident to assembly Right Plane                           Position wheels while allowing rotation

  02_Shafts                              Shaft concentric to wheel bore, rotation locked; outer end flush with wheel outer face                                  Transfer rotation and locate shafts axially

  03_Front_Bearings / 04_Rear_Bearings   Bearing bore concentric to shaft, rotation unlocked; distance mates; bearing Top Plane parallel to assembly Top Plane   Locate stationary housings around rotating shafts

  05_Sprockets                           Sprocket bore concentric to shaft, rotation locked; distance from outer bearing                                         Transfer torque and align chain planes

  06_Coupling                            Coupling Ø12 bore concentric to rear shaft, rotation locked; 15 mm engagement distance                                  Connect rear shaft to motor output

  07_Motor                               Motor Ø8 shaft concentric to coupling bore, rotation unlocked; 5 mm housing gap; Top Plane parallel                     Position stationary motor placeholder

  08_Transmission                        Belt mate and generated lock-to-sketch mate                                                                             Synchronize sprockets and locate chain envelope

  09_Initial_Alignment (if retained)     Temporary wheel-plane alignment mates                                                                                   Establish matching initial stripe positions; suppress during motion
  ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

Typical mate suffixes: `_Axis`, `_Centre`, `_Flush`, `_Gap`, `_Orientation`, `_Engagement`. The intended mechanism has one shared rotational degree of freedom. Do not lock bearing-to-shaft or motor-to-coupling rotation. Do not leave temporary wheel alignment mates active during playback.

## 6. Chain transmission

The SolidWorks Belt/Chain assembly feature (`FT_Chain_Transmission`, originally `Belt1`) links the two sprockets. The nominal chain pitch is 9.525 mm (consistent with ANSI #35 pitch) and each sprocket has 18 teeth. Pitch alone does not establish a complete chain specification.

Pitch diameter: `D = p / sin(180° / N) ≈ 54.85 mm`.

The pulley diameter overrides should both use the pitch diameter rather than the 60 mm solid disc diameter. Engage Belt and Create Belt Part were used in the intended setup. Belt thickness offset and driving belt length should remain disabled for the nominal fixed-centre model.

Generated mates: `MT_Chain_Transmission` (original `BeltMate1`) and `MT_Chain_Path_Lock` (original `LockToSketchMate1`). Retain the generated path-lock relationship.

The chain part uses the generated externally referenced closed path (`SK_Chain_Path`), a perpendicular reference plane (`PL_Chain_Profile`), a centred 12 × 5 mm rectangular profile (`SK_Chain_Profile`), and a Swept Boss/Base (`FT_Chain_Envelope`). Do not delete or break the path's external references.

**Known verification item:** The ideal continuous path length for equal 54.85 mm pitch diameters and 300 mm centre spacing is approximately 772.32 mm. A previous assembly display showed 780.43 mm. The user confirmed a pulley diameter of approximately 54.85 mm, but the cause of the length discrepancy has not been independently verified. Check both pulley overrides, actual axle spacing and thickness settings. The continuous sweep is not a discrete roller-chain length calculation; select a real link count and tensioning arrangement before fabrication.

Intentional overlap exists between the solid sprocket discs and the swept chain envelope. The sweep does not animate individual links.

## 7. Shared parametric equations

The following is the intended baseline reconstructed from the modelling process. Compare against the actual linked TXT file before replacing or editing it. Keep only one definition of each variable.

``` text
"WheelDiameter" = 150mm
"WheelRadius" = "WheelDiameter" / 2
"DT_WheelWidth" = 45mm
"DT_Wheelbase" = 300mm
"Stripe_Width" = "WheelDiameter" * 0.0533
"Stripe_Length" = "WheelDiameter" * 0.2
"Center_Offset" = "WheelDiameter" / 3
"DT_ShaftDiameter" = 12mm
"DT_FrontShaftLength" = 180mm
"DT_RearShaftLength" = 200mm
"DT_BearingWidth" = 20mm
"DT_BearingHousingWidth" = 60mm
"DT_BearingHousingHeight" = 35mm
"DT_WheelBearingGap" = 10mm
"DT_BearingFaceGap" = 50mm
"DT_BearingCentreSpacing" = "DT_BearingFaceGap" + "DT_BearingWidth"
"DT_ChainPitch" = 9.525mm
"DT_SprocketTeeth" = 18
"DT_SprocketPitchDiameter" = "DT_ChainPitch" / sin(180deg / "DT_SprocketTeeth")
"DT_SprocketOuterDiameter" = 60mm
"DT_SprocketThickness" = 6mm
"DT_SprocketHubDiameter" = 25mm
"DT_SprocketHubLength" = 20mm
"DT_SprocketBearingGap" = ("DT_BearingFaceGap" - "DT_SprocketHubLength") / 2
"DT_CouplingDiameter" = 30mm
"DT_CouplingLength" = 35mm
"DT_CouplingInternalGap" = 5mm
"DT_CouplingEngagement" = ("DT_CouplingLength" - "DT_CouplingInternalGap") / 2
"DT_MotorDiameter" = 60mm
"DT_MotorLength" = 120mm
"DT_MotorShaftDiameter" = 8mm
"DT_MotorShaftLength" = 20mm
"DT_MotorCouplingGap" = "DT_MotorShaftLength" - "DT_CouplingEngagement"
"DT_ChainWidth" = 12mm
"DT_ChainThickness" = 5mm
"DT_MotorRPM" = 20
```

To modify: edit the linked TXT, open Tools → Equations, confirm the external file link, and force rebuild (Ctrl+Q). Check dependent parts and mates. If a mate field does not accept an equation directly, create the numeric mate first and link its dimension through the Modify dialog or Equations manager. Pulley overrides and Motion Study speed may require manual updates. Shaft lengths, bore dimensions and outer sprocket diameter are not automatically derived from all related geometry; review compatibility after changes.

## 8. Motion study

A motor-driven motion study was successfully played in SolidWorks. Intended settings:

  Setting           Value
  ----------------- ------------------------------------------
  Study name        `MS_Drivetrain_20RPM`
  Study type        Animation
  Motor name        `MOT_Rear_Drive`
  Motor selection   Rear drivetrain shaft cylindrical face
  Speed             Constant 20 RPM
  Duration          15 seconds (five revolutions)
  Transmission      1:1; wheels rotate in the same direction

The virtual motor acts on the rear shaft because the motor CAD placeholder is one solid body. The housing must remain stationary. The chain envelope is stationary while the wheels, shafts, sprockets and coupling rotate. Animation is a kinematic demonstration, not a torque or soil-load simulation.

Theoretical no-slip speed: `v = πDN/60 = π(0.15)(20)/60 = 0.157 m/s` (9.42 m/min). Actual field speed depends on slip, loading and stop-and-go operation.

To replay: open Motion Study, Calculate, then Play. To prevent unwanted camera movement, right-click Orientation and Camera Views and disable playback of view keys. Use Save Animation to export a video in an available format.

## 9. Opening, sharing and verification

1.  Keep the assembly, parts and equation TXT together. Open the parent assembly rather than the chain part alone.
2.  Resolve missing component or equation references if prompted. Preserve the chain's in-context references.
3.  Force rebuild with Ctrl+Q and inspect the feature tree for errors.
4.  Use Evaluate → Measure to check the 300 mm wheelbase, 70 mm bearing centre spacing, 10 mm wheel-to-bearing gap, 15 mm sprocket clearances and 5 mm motor housing gap.
5.  Use Evaluate → Interference Detection; distinguish intended chain/disc overlap from unintended interference.
6.  Drag a wheel or replay the study to verify synchronized rotation and stationary housings.
7.  Test a small wheelbase change on a backup, confirm the chain updates, and restore the original value.
8.  Use File → Pack and Go to share the assembly. Verify that the linked equations TXT is included; copy and relink it separately if needed. Reopen the packaged copy to check references.

## 10. Chassis integration and remaining work

The nominal overall longitudinal wheel envelope is 450 mm (300 + 150). The rear drivetrain axial envelope is approximately 345 mm from the outer wheel face: `200 + (35 − 15) + 5 + 120`. This extends approximately 300 mm inward from the inner wheel face, excluding mounting hardware.

**Packaging issue:** the original chassis side housing was nominally 100 mm wide. The current inline arrangement cannot fit wholly within that compartment as designed. Resolve motor placement, shaft lengths and bearing supports while preserving crop and soil-loosening mechanism clearance. Consider a parallel/offset motor drive or revised housing dimensions. Do not duplicate the drivetrain until the packaging is resolved.

  ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
  Remaining task                                       Status / rationale
  ---------------------------------------------------- ----------------------------------------------------------------------------------------------------------------------------
  Integrate chassis and establish wheel track          Pending chassis geometry

  Resolve motor packaging                              High priority; nominal envelope too wide

  Opposite-side drivetrain                             Create opposite-hand arrangement, keeping both motors at the rear; use flexible subassemblies if internal motion is needed

  Select actual motor, bearings, chain and sprockets   Pending torque/load calculations and supplier dimensions

  Shaft strength and bearing loads                     Not validated

  Bearing plates and motor brackets                    Not modelled

  Keys/clamping hubs, collars, spacers, fasteners      Not modelled; required for physical torque transfer and retention

  Chain link count, tensioning and alignment           Not finalized

  Chain guard and debris protection                    Required for field use and worker safety

  Full robot clearance and motion checks               Pending integration
  ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

## 11. Completion status and limitations

-   Individual conceptual parts and single-side assembly: completed in the modelling workflow.
-   Belt/Chain relationship, swept chain and wheel alignment: completed in the modelling workflow.
-   Motion generation: user confirmed successful playback.
-   Final interference report, parametric stress tests, saved video and packaged file audit: not confirmed.
-   Manufacturing validation: outstanding.

This README documents the agreed modelling process and nominal dimensions, not an independent inspection of the final native SolidWorks files. Verify actual feature names, saved file names, equation links, dimensions and study settings against the assembly before release.
