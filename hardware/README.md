# Hardware

Licence: CERN-OHL-P-2.0 (see `LICENSES/`).

- `pcb/kicad/` — controller board schematics (8 sheets: power, MCU, inputs, relay outputs, motion control, encoder, communication, status), KiCad project and custom symbol library. The PCB layout file (`.kicad_pcb`) is not available; `pcb/3d/PCB_DELTA.step` is the board 3D export.
- `pcb/bom/ibom.html` — interactive BOM.
- `mechanical/drawings_2d/` — fabrication drawings (laser cutting, sheet-metal bending, machined rods, assembly).
- Simscape/CAD geometry used by the twin: `matlab/SIMULINK/*.STEP`; RViz meshes: `ros2_ws/src/delta_description/meshes/*.STL`.
- Full SolidWorks assembly (168 MB) is distributed as a release asset, not in git.

Vendor datasheets (servo drives, ICs) are not redistributed; links are listed in `docs/PROVENANCE.md`.
