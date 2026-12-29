---
title: "Arm Mechanics Decisions"
type: decisions
status: draft
version: 0.1.0
component: "arm-mechanics"
date: 2026-12-29
---

# Arm mechanics decisions

A changed decision gets a new row. The old row stays, marked **Superseded by M-xxx (date)**.

| ID    | Decision                                                     | Rejected                                                        | Status   | Rationale                                                                                                                       |
|-------|--------------------------------------------------------------|-----------------------------------------------------------------|----------|---------------------------------------------------------------------------------------------------------------------------------|
| M-001 | **Generic arm: precision first, 0.25 kg payload.**           | A welding arm with a 2 kg torch                                 | Accepted | The gears and brakes for 2 kg cost several times more.                                                                          |
| M-002 | **Strain-wave gears on joints 1 to 3.**                      | Planetary gears with 20 arcmin of play                          | Accepted | The arm's length multiplies the play. 20 arcmin at the shoulder moves the flange by 2.4 mm, 20 arcsec by 0.04 mm.               |
| M-003 | **Finished gear units with their own output bearing.**       | Bare cup gears                                                  | Accepted | A cup gear needs a bearing and a machined housing for each joint.                                                               |
| M-004 | **Belts on joints 4 to 6.**                                  | Gears                                                           | Accepted | They are light, have almost no play, and give the small torque that the wrist needs. Weight at the wrist costs shoulder torque. |
| M-005 | **Bare 42 mm BLDC motors with an encoder, on e-foc drives.** | Joint modules with a built-in driver                            | Accepted | The arm's controller already speaks to e-foc nodes. The motors are close to the ones that e-foc models.                         |
| M-006 | **Power-off brakes on joints 2 and 3 only.**                 | No brakes; brakes on all joints                                 | Accepted | Without them the arm drops when the power goes. The other joints carry little or no weight.                                     |
| M-007 | **Home switch plus encoder index on each joint.**            | Locating pins at each power-up; absolute encoders at the joints | Accepted | The switch only selects the motor turn, so a cheap one is enough.                                                               |
| M-008 | **All plates 5 or 6 mm, laser cut.**                         | 7 to 10 mm plates                                               | Accepted | The chosen supplier lists laser-cut aluminium up to 6 mm. Thicker plates need milling.                                          |
| M-009 | **Upper arm and turret from two clamped plates.**            | One 6 mm plate; two plates with a gap                           | Accepted | One plate bends too much. The elbow housing passes 2 mm beside the arm, so there is no room for a gap.                          |
| M-010 | **No housing for the drive boards, no camera mount.**        | A base box; a camera and motion-sensor mount                    | Accepted | They add cost and parts. The camera mount also blocked joint 6. The tool flange can carry one later.                            |
| M-011 | **Shoulder 225 mm above the table.**                         | The reference arm's 150 mm                                      | Accepted | The joint 1 motor hangs under its gear and needs the height.                                                                    |
