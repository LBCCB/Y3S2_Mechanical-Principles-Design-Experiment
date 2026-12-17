# Spatial Positioning Mechanism (3D Printer)

A Cartesian 3D-printer-style positioning platform that draws programmed trajectories with a 0.5 mm pen — final project for **ME316 Mechanical Principles Design Experiment** at SUSTech (Year 3, Semester 2).

## Overview

- Three-axis frame (X/Y timing-belt drives and Z ball screw) targeting a 250 × 250 × 250 mm workspace
- Multiple transmission types integrated: synchronous belts, ball screw, flexible couplings and a printed pen holder
- Controlled by an **MKS Robin Nano** board with TMC2209 stepper drivers over USB serial using G-code, without modifying the factory firmware
- Python controller supports homing, sample-block height measurement, trajectory loading and batch G-code execution for smooth drawing motion
- Reported final results: ±0.5 mm positioning accuracy and required drawing task completed within 2 minutes

## Repository Layout

| Path | Contents |
| --- | --- |
| `src/robin_nano_control.py` | Interactive MKS Robin Nano serial controller (G-code, trajectories, height measurement) |
| `src/generate_report.py` | Script used to generate/format the project report |
| `src/trajectories/` | Example trajectory files (`X,Y` coordinate points) |
| `hardware/cad/` | SolidWorks assembly and part files |
| `docs/` | Final report, operating guide, grading criteria and reference report |

## Usage

1. Connect the MKS Robin Nano to the PC over micro USB and power the board with 12 V / 24 V.
2. Install `pyserial`, then run:

   ```bash
   cd src
   python robin_nano_control.py
   ```

3. Follow the on-screen workflow: `home` → `measure` → load trajectory → position → execute. Full command reference: `docs/user-guide.docx`.

## Documentation

- `docs/final-report.docx` — full project report
- `docs/user-guide.docx` — operating instructions
- `docs/grading-criteria.docx` — project specification and grading rubric
- `docs/reference-report-3dprinter.pdf` — reference report
