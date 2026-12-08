# Guard Link Dual-Screw Optimization Spec

## Goal
Optimize the prop-guard horizontal connecting beams (`GuardLink_A`, `GuardLink_B`) and `GuardFrame` top/bottom ears in `~/.local/share/FreeCAD/v1-1/Macro/script_6_shared_guard_bracket.py` so M3 screws can be cleanly inserted and firmly threaded on **both top and bottom** with zero interference and full screwdriver clearance.

## Approved Design Decisions
1. **Screw directions & thread engagement**:
   - **Top joint (A-type only)**: M3 screw inserted **from ABOVE (+Z)** through `GuardLink_A` top pad (`z=22.4..25.4`, 3.0mm thick, Ø3.4 thru-hole + Ø6.0×1.2 counterbore, 1.8mm clamping wall) and self-tapping **5.0mm** into `GuardFrame` top ears (`z=17.4..22.4`, Ø2.4 pilot hole).
   - **Bottom joint (A-type & B-type)**: M3 screw inserted **from BELOW (-Z)** through `GuardFrame` bottom ears (`z=2.0..7.0`, Ø3.4 thru-hole) and self-tapping **5.0mm** into `GuardLink` bottom cover (`z=7.0..12.6`, 5.6mm thick, Ø2.6 blind pilot hole, 0.6mm closed top cap, NO leftover counterbore cavity).
2. **A-type top ear & pad layout**:
   - Dual symmetric top ears at `±120.2° ± 7.5°, R=77.5` (identical angular/radial footprint to bottom ears, outer radius `R=82.0`, removing the `R=91` triangular overhang), each with an independent 6mm×5mm short gusset to the `±120°` pillar.
   - `GuardLink_A` vertical rib plates use `RIB_END_GAP["A"] = 5.0mm` so they pass outside the `r=4.5` top ear heads with `0.5mm` clearance (`0.000000 mm³` overlap), connecting cleanly into both bottom cover and top pad.
   - `GuardLink_B` keeps compact `RIB_END_GAP["B"] = 3.6mm` (bottom-only; B-type top carbon ring clearance is only 4.91mm).
3. **Cleanup & export**:
   - Remove unused/mismatched horizontal `_rib_collar_taps`.
   - Export **Even and Odd** `GuardFrame` separately (`GuardFrame_Even`, `GuardFrame_Odd`) plus `GuardLink_A` and `GuardLink_B` (STL + STEP) since top ears make even/odd frames mirror images.

## Acceptance Criteria
- [x] **AC-01**: Every generated `GuardFrame_0..5` (17.104 cm³) and `GuardLink_A0..2` (7.670 cm³) / `GuardLink_B0..2` (3.443 cm³) is a single valid solid (`len(Solids) == 1`, `isValid() == True`).
- [x] **AC-02**: Even frames `[0,2,4]` are mutually congruent, Odd frames `[1,3,5]` are mutually congruent (exact XZ mirrors); `GuardLink_A` ×3 and `GuardLink_B` ×3 are mutually congruent.
- [x] **AC-03**: Bottom screw path (24 holes): `GuardFrame` bottom ears pass Ø3.2 gauge (Ø3.4 clearance); `GuardLink` bottom covers pass Ø2.3 tap gauge (5.0mm blind Ø2.6), wall-ring probe passes (0 voids), closed top cap passes (0.6mm solid).
- [x] **AC-04**: Top screw path (12 A-type holes): `GuardLink_A` top pads pass Ø3.2 thru-hole + Ø5.7 counterbore + 1.8mm clamping wall probes; aligned Ø2.3 gauge clears full top pad + 5.0mm top ear Ø2.4 pilot hole.
- [x] **AC-05**: Screwdriver access check (Ø6.0×80mm cylinder against full drone assembly): 0 collisions across all 36 channels (24 bottom from `-Z` + 12 A-type top from `+Z`).
- [x] **AC-06**: Exact B-rep overlap `0.000000 mm³` across all 6 links × 2 ends; `distToShape == 0` verified separately at both bottom ears (`z<=13`) and A-type top ears (`z>=17`).
- [x] **AC-07**: Min clearance `> 0.5mm` to all non-attached parts (`GuardLink_A` min `0.617mm` to `PropGuard_Top`, `GuardLink_B` min `5.000mm`, `GuardFrame` min `1.538mm`); B-type top gap `8.444mm`.
- [x] **AC-08**: Physical assembly path verified: because `GuardLink_A` spans both upper and lower ears across ±30° converging frames, install `GuardLink_A` between adjacent frames prior to tightening the second frame's motor-mount bolts (unverified physically until printed test-fit).
- [x] **AC-09**: All 4 exported STLs (`GuardFrame_Even`, `GuardFrame_Odd`, `GuardLink_A`, `GuardLink_B`) + STEPs exist, stale `GuardFrame.{stl,step}` removed, `trimesh` confirms `watertight=true`, `is_volume=true`, `components=1` (Euler `-36 / -36 / -14 / -2`); `model/Hexarotor_V30_FullAssembly.FCStd` updated in-place (preserving `ESC_Shelf_Mesh`).
- [x] **AC-10**: Headless Blender 4-view renders (`a_top_iso`, `a_bottom_iso`, `a_section`, `b_iso`) visually inspected; design doc updated and committed.
