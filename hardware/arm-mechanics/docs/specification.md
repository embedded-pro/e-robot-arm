---
title: "Arm Mechanics Specification"
type: specification
status: draft
version: 0.1.0
component: "arm-mechanics"
date: 2026-12-29
---

# Arm mechanics specification

Every figure is calculated or simulated. None is measured.

## Geometry

The lengths are the OPW parameters of [arm-kinematics.md](../../../documentation/theory/arm-kinematics.md).

| a1 | a2 | b | c1     | c2     | c3     | c4    |
|----|----|---|--------|--------|--------|-------|
| 0  | 0  | 0 | 225 mm | 160 mm | 200 mm | 45 mm |

- Reach, shoulder axis to tool flange: 405 mm.
- Mass: 7.6 kg, without cables and drive boards.
- Foot plate: 210 × 210 mm.
- Tool flange: ISO 9409-1-31.5-4-M5.

## Joints

| Joint | Range       | Drive                    | Ratio   | Motor   | Brake | Continuous torque | Worst static load |
|-------|-------------|--------------------------|---------|---------|-------|-------------------|-------------------|
| 1     | ±165°       | Strain-wave gear ARM-401 | 100:1   | ARM-403 | —     | 4.4 N·m           | 0                 |
| 2     | −72° to 95° | Strain-wave gear ARM-401 | 100:1   | ARM-404 | Yes   | 8.7 N·m           | 7.7 N·m           |
| 3     | ±104°       | Strain-wave gear ARM-402 | 100:1   | ARM-403 | Yes   | 4.4 N·m           | 2.7 N·m           |
| 4     | ±165°       | Belt ARM-504, 112 : 16   | 7:1     | ARM-403 | —     | 0.39 N·m          | 0.22 N·m          |
| 5     | ±100°       | Belt ARM-505, 94 : 16    | 5.875:1 | ARM-403 | —     | 0.33 N·m          | 0.17 N·m          |
| 6     | ±165°       | Belt ARM-506, 64 : 16    | 4:1     | ARM-403 | —     | 0.23 N·m          | 0                 |

The load includes a 0.25 kg payload, 30 mm in front of the flange. The torque assumes an efficiency of 70 % for the gears
and 90 % for the belts. No joint's drive turns another joint.

Each motor carries an encoder with an index pulse on its rear shaft (ARM-406, ARM-407). The home switch (ARM-408) only
selects the motor turn; the index pulse gives the position.

## Requirements and evidence

| Requirement | As designed                                                                                                             | Evidence                                            |
|-------------|-------------------------------------------------------------------------------------------------------------------------|-----------------------------------------------------|
| REQ-MEC-001 | a1, a2 and b are 0. The motors of joints 5 and 6 ride on the links that they turn from                                  | Model                                               |
| REQ-MEC-002 | 405 mm                                                                                                                  | Model                                               |
| REQ-MEC-003 | 13 % torque margin at joint 2, 60 % or more at the others                                                               | Calculation                                         |
| REQ-MEC-004 | 0.10 mm in the worst case, 0.06 mm combined                                                                             | Calculation from the seller's 20 arcsec             |
| REQ-MEC-005 | Rubber stops on joints 1 to 3; stops on the pulleys or the forks of joints 4 to 6                                       | Model, each joint swept alone                       |
| REQ-MEC-006 | One switch per joint. Joint 1 presses its switch before the +165° stop only                                             | Model                                               |
| REQ-MEC-007 | 0.25 N·m at the motor shaft, about 25 N·m at the joint, against 7.7 N·m                                                 | Calculation                                         |
| REQ-MEC-008 | ARM-305, ARM-307, ARM-310, ARM-313                                                                                      | Model                                               |
| REQ-MEC-009 | Lowest factor 2.85: the upper arm, 50 N sideways, if its two plates slip                                                | Stress simulation, sideways, leaning and push loads |
| REQ-MEC-010 | Plates of 5 or 6 mm, turned parts and prints. ARM-115 and ARM-116 need a bored seat, ARM-601 is cut and tapped to order | BOM                                                 |
| REQ-MEC-011 | ARM-202                                                                                                                 | Drawing                                             |
| REQ-MEC-012 | Four 8.5 mm holes in ARM-101                                                                                            | Drawing                                             |
| REQ-MEC-013 | 24 V; 1.8 A and 3.4 A rated; A/B/Z encoder                                                                              | Motor listing                                       |

The simulations leave out the screws, shocks, repeated loads and heat.

## Limits

- **Folded down:** the wrist can hit the foot plate. The joint limits alone do not prevent it. The controller's workspace
  check must do so.
- **Combined motion:** 40 poses were checked, not the whole range.
- **Power loss:** joints 1, 4, 5 and 6 have no brake. The wrist can sag.
- **Upper arm:** ARM-109 and ARM-110 act as one plate only while their ten screws clamp. The sideways bend is about
  0.6 mm clamped and 2.3 mm slipping, at 50 N on the wrist.
- **Tool position:** the gearing play leaves out belt stretch, bearing play, bending and calibration.
- **Not in this folder:** the drive boards, the wiring, the emergency stop and a gripper.

## Not confirmed

The drawings mark the sizes that depend on U1 to U4.

| ID | Item                                                     | Made parts that depend on it                | Closed by                     |
|----|----------------------------------------------------------|---------------------------------------------|-------------------------------|
| U1 | Gears ARM-401 and ARM-402: order codes, input bore, size | See `status` in the BOM                     | The maker's current drawing   |
| U2 | Motors ARM-403 and ARM-404: rear shaft, face pattern     | See `status` in the BOM                     | A measured motor              |
| U3 | Encoder board ARM-406: outline and connector             | ARM-301, ARM-302                            | A measured board              |
| U4 | Pulley ARM-507: hub size                                 | ARM-115, ARM-307, ARM-310, ARM-311, ARM-313 | A measured pulley             |
| —  | All tolerances on the drawings                           | All made parts                              | A check by a qualified person |
| U5 | The 168 mm belt ARM-506: a source                        | ARM-311, ARM-312, ARM-313                   | A delivered belt              |

Five made parts keep walls of 1.0 to 1.1 mm, because a bought part fixes the hole pattern: ARM-103, ARM-115, ARM-306,
ARM-307 and ARM-311.
