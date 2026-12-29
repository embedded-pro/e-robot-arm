# Arm mechanics

The mechanics of the six-joint arm: parts, part numbers, drawings, model and specification.

> **Status: concept.** The drawings are at revision B. Nobody has built or tested it. The drawings are for a quote only. Do not order made
> parts before the items in [Not confirmed](docs/specification.md#not-confirmed) are closed and a qualified person has
> checked the design.

![The arm, bent, on its foot plate](docs/arm.png)

| Folder or file                                   | Contents                                                                   |
|--------------------------------------------------|----------------------------------------------------------------------------|
| [`bom/bom.csv`](bom/bom.csv)                     | Every part: number, manufacturer's number, quantity per assembly, material |
| `cad/six-joint-arm.FCStd`                        | The whole arm, FreeCAD                                                     |
| `cad/six-joint-arm.step`                         | The whole arm, STEP. The part names are the BOM's `model_name`             |
| `parts/`                                         | Each made part: STEP and drawing (PDF), and DXF (1:1, mm) for the plates   |
| [`docs/specification.md`](docs/specification.md) | What the arm is, how it meets its requirements, what is not confirmed      |
| [`docs/decisions.md`](docs/decisions.md)         | Why it is built this way                                                   |

The requirements are in
[`mechanics.yaml`](../../documentation/requirements/mechanics/mechanics.yaml) (`REQ-MEC-*`).

## Part numbers

| Range          | Parts                          |
|----------------|--------------------------------|
| ARM-010 to 070 | Assemblies                     |
| ARM-1xx        | Laser-cut plates               |
| ARM-2xx        | Turned parts                   |
| ARM-3xx        | Printed parts                  |
| ARM-4xx        | Gears, motors, brakes, sensors |
| ARM-5xx        | Bearings, belts, pulleys       |
| ARM-6xx        | Posts, spacers, rubber         |
| ARM-7xx        | Screws, nuts, washers          |

A number is never reused. A part that no longer fits its older revision gets a new number.

## Assemblies

| Number  | Assembly      | Turns on | Main parts                                                |
|---------|---------------|----------|-----------------------------------------------------------|
| ARM-010 | Base          | —        | Foot plate, posts, deck, joint 1 gear and motor           |
| ARM-020 | Turret        | Joint 1  | Turret plates, shoulder plate, joint 2 gear, motor, brake |
| ARM-030 | Upper arm     | Joint 2  | Two clamped arm plates, joint 3 gear, motor, brake        |
| ARM-040 | Elbow housing | Joint 3  | Elbow plate and housing, joint 4 motor and bearings       |
| ARM-050 | Forearm       | Joint 4  | Spindle, fork, joint 5 motor and bearings                 |
| ARM-060 | Wrist         | Joint 5  | Wrist block, joint 6 motor and bearings                   |
| ARM-070 | Tool flange   | Joint 6  | Tool flange and pulley                                    |

A bought gear counts in the assembly that carries its fixed ring. Threadlocker (medium strength) is not in the BOM.

## Making the parts

| Parts   | Process                                                                                               | Send                                                       |
|---------|-------------------------------------------------------------------------------------------------------|------------------------------------------------------------|
| ARM-1xx | Laser cutting, then tapping and countersinking. Bore or ream the bearing seats of ARM-115 and ARM-116 | STEP or DXF, and the PDF                                   |
| ARM-2xx | Turning, then milling and tapping                                                                     | STEP and PDF                                               |
| ARM-3xx | MJF (or SLS), PA12                                                                                    | STEP. Finish the sizes marked FINISH on the PDF afterwards |

- STEP files show a thread as a plain hole at drill size. The PDF gives the thread.
- In a DXF, cut only the layer `CUT`. The layers `THREAD_INFO_NOT_CUT` and `COUNTERSINK_INFO_NOT_CUT` are information.
- Take 6061-T6. Ask before you accept 5052-H32: it is about 30 % weaker.
