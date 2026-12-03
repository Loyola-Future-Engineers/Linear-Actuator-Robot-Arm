# FEA assumptions: upper-arm plate

* **Model:** 2-D linear-elastic plane stress with constant-strain triangles (scikit-fem). The mesh comes from the same outline as the CAD plate, including the four bores and two lightening holes. Fillets are approximated by a ±5 mm buffer.
* **Material:** printed PETG, E = 2000 MPa, ν = 0.38 (typical values, assumed). The allowable is 20 MPa, derated from about 45 MPa in-plane UTS to cover layer voids, creep and notch effects.
* **Thickness:** 5 mm. Each plate takes half of every actuator force; the two plates are assumed to share load equally.
* **Load case (jam):** the tool is blocked at full reach (θ1 = 10°, θ2 = −30°) and both actuators apply their full motor-limited force of 98.9 N, so 49.5 N per plate. The forces act at P1 (shoulder actuator) and G2 (elbow actuator), along the actuator lines. All four push/pull combinations were run.
* **Boundary conditions:** the shoulder (S) and elbow (E) bearing bores are fully fixed. Each pin load is spread over the half of its bore facing the load.
* **Exclusions:** elements touching idealised supports or load nodes are excluded from the reported maximum because they carry singular stresses. Those values are reported separately as "incl_supports".
* **Not modelled:** out-of-plane bending from stub-pin overhang, layer-adhesion (Z) strength, fatigue, creep, contact and plasticity. Pin-bore bearing stress was checked by hand: 49.5 N / (6 mm × 5 mm) = 1.7 MPa.
* **Status:** this is a numerical simulation that was actually run (`simulations/scripts/fea_upper_arm_plate.py`). It is not a physical test.
