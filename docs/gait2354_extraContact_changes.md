# gait2354 AFO extra-contact model

`models/gait2354_afo_extraContact.osim` is based on the existing `gait2354_afo.osim` from `Moco/moco_gait2354/models`. Its contact geometry and force parameters are adapted from `ref_gait2354_extraContact.osim` in the same folder. The rest of the original model, including 23 coordinates, 54 Thelen2003 muscles, both AFO PathActuators, and joints, is retained. Subtalar and MTP joints are not welded.

| | Existing gait2354 AFO | Extra contact |
|---|---|---|
| Contact spheres / forces | 2 per foot: heel and front, both on calcaneus | 6 per foot: `s1`–`s4` on calcaneus; `s5`–`s6` on toes |
| Sphere radii | heel 0.035 m, front 0.015 m | 0.032 m for all spheres |
| Elastic stiffness | 3,067,776 | 1,000,000, from reference |
| Dissipation | 2 s/m | 2 s/m |
| Static / dynamic / viscous friction | 0.8 / 0.8 / 0.5 | 0.8 / 0.8 / 0.5 |
| Transition velocity | 0.2 m/s | 0.2 m/s |

The reference is scaled: its foot/toe mesh scale is 0.9139243779317624, whereas the target's is 1. The MTP frame translation has the same ratio. To transfer the reference layout to the target foot, sphere local x and z coordinates were divided by this ratio for both calcaneus and toes; local y and the 0.032 m radii were retained. This is a geometry-based transfer, not a subject-specific calibration. Inspect the placement and calibrate it against measured GRF/CoP before relying on it. Sphere count alone does not establish higher force accuracy.

The force names are `SmoothSphereHalfSpaceForce_s1_r` through `s6_r` and the corresponding `_l` names. Existing code that assumes `contactHeel_*` and `contactFront_*` must be updated. Sphere-level forces must be summed per foot before computing net GRF and gated propulsion. Contact forces, effective ground stiffness, and the onset of contact change; an old trajectory can be an initial guess, but is not automatically a dynamically consistent solution for this model.

Validation: XML comparison confirmed that all non-contact elements match the base model apart from the model name. OpenSim 4.5.2 loaded the file and initialized its system in MATLAB: 23 coordinates, 54 muscles and 13 contact geometries (12 spheres and the floor). The initialization reported missing visualization meshes; simulation convergence and GRF/CoP accuracy were not tested.
