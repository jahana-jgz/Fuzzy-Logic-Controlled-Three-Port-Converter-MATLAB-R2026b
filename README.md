# Fuzzy Logic-Controlled Three-Port Converter for Off-Grid Solar EV Charging — MATLAB R2026b

The power stage is the three-port DC–DC converter (TPC) from Ahmadian, Abbasi & Kashani, *"Three-Port DC–DC Converter With Enhanced Operational Capability, Optimized Power Management, and Superior Structural Characteristics"*, IEEE TIE 2026 (Fig. 3 / Table I). It is used as an off-grid solar EV charger with a fuzzy EMS, a station battery, an electrolyzer and PV curtailment, as described in the patent spec.

## Why the old model cannot be opened in R2026b

Your `ThreePortConvNew.slx` (R2022a) was built from **Specialized Power Systems** blocks: `powergui`, `Mosfet`, `Diode`, `Series RLC Branch`, `PV Array` and `Battery`. MathWorks removed that library from Simscape Electrical in R2026a. This project rebuilds the system so that it needs only:

* **Simulink**
* **Fuzzy Logic Toolbox** (optional: if it is missing, a built-in Mamdani implementation with the same rule base is used automatically)

## How to run

```matlab
cd TPC_R2026b
build_TPC_FuzzyEV_model     % creates TPC_FuzzyEV_R2026b.slx (about 20 s)
run_TPC_simulation          % simulates scenarios A and B, plots and saves ./results
```
Each scenario is 2.5 s of simulated time at a 0.2 µs step (100 points per 50 kHz switching period), which is roughly 12.5 million steps. If the run is too slow, set `P.Ts = 4e-7` in `TPC_params.m`.

To run only one scenario: `scenarioList = {'B'}; run_TPC_simulation`

## Simscape Electrical version (circuit drawn with real components)

`build_TPC_FuzzyEV_Simscape.m` builds **TPC_FuzzyEV_Simscape_R2026b.slx**. Its control side is identical to the main model. The converter block is replaced by a Simscape subsystem with:

* 4 × MOSFET (Ideal, Switching), each with a body diode and a gate driver
* diodes D1 and D2, inductors L1 and L2, capacitors C1, C2 and Cin
* current and voltage sensors
* controlled sources for the PV array, station battery, EV battery and electrolyzer; their values come from `tpc_ssc_meas.m`

Requirements: R2025a or newer, with Simscape and Simscape Electrical.

```matlab
build_TPC_FuzzyEV_Simscape
mdlName = 'TPC_FuzzyEV_Simscape_R2026b'; run_TPC_simulation   % results -> results_simscape/
resDir = 'results_simscape'; extra_plots
```

Notes:

* Ports are connected by name with `simscape.addConnection`, after looking up each block's port names with `simscape.connectionPortProperties`. If a block parameter name differs in your release, the script prints a warning and keeps the default.
* Simscape is slower than the code model. To speed it up, set `P.sscSolver = 'NE_PARTITIONING_ADVANCER'` or `P.Ts = 5e-7` in `TPC_params.m`, or shorten `P.Tstop`.

## Files

| File | Purpose |
|---|---|
| `TPC_params.m` | All parameters (paper Table VI components, PV, batteries, electrolyzer, fuzzy sets/rules, gains, scenarios). Also creates `emsFIS` (`mamfis`) and saves `EMS_fuzzy.fis` |
| `build_TPC_FuzzyEV_model.m` | Builds the Simulink model programmatically |
| `run_TPC_simulation.m` | Runs scenarios, makes figures, prints a summary table |
| `extra_plots.m` | Extra presentation figures: PV operating points, power balance/efficiency, mode transitions (run after `run_TPC_simulation`) |
| `tpc_plant.m` | Switching circuit of the TPC (Fig. 3): 4 MOSFETs + body diodes, D1, D2, L1, L2, C1, C2, Cin. Also models the PV single-diode array, 24 V station battery, 48 V EV battery and PEM electrolyzer (H₂ in NL/min) |
| `tpc_ems_inputs.m` | Fuzzy inputs: Pnet = (Pav − Pev)/Prated and battery SOC |
| `tpc_fuzzy_ems.m` | Fallback Mamdani FIS (identical to `emsFIS`) |
| `tpc_ems_mode.m` | Mode selection, battery/EV/electrolyzer references, curtailment, hysteresis and dwell time |
| `tpc_mppt.m` | P&O MPPT plus constant-power (curtailment) tracking |
| `tpc_ctrl.m` | Cascaded PI loops per mode, feed-forward from paper eqs. (18)–(21), bumpless mode transfer |
| `tpc_pwm.m` | Gate signals per Table I (state I / II / III sequencing) |
| `build_TPC_FuzzyEV_Simscape.m`, `tpc_ssc_meas.m` | Simscape Electrical version of the model (see above) |
| `tpc_scenario.m`, `tpc_pv_table.m` | Test profile and PV maximum-power-point table |
| `results_preview/` | Expected figures, produced from a verified copy of this code (see Verification below) |

The model has one MATLAB Function block per function above. The code is embedded in the blocks, so the `.slx` works on its own once it is built.

## Converter and operating modes

Circuit nodes: L1 from PV to node A; S1 from A to ground; D1 from A to B; D2 from B to the DC bus O; C1 from B to M; S3 between M and N; L2 from the battery to N; S2 from N to ground; S4 between N and O; C2, the EV and the electrolyzer on O.

| Patent mode | Paper mode | Switching (Table I) | Control |
|---|---|---|---|
| 1 PV → EV | 1 | S1 | MPPT, or constant-power point with EV-current trim |
| 2 PV → station battery | 5 | S1, then S4 | MPPT/CPG on S1; S4 regulates the bus at 48 V |
| 3 PV → EV + battery | 4 | S1, then S4 | MPPT on S1; S4 regulates the EV current, battery takes the rest |
| 4 Battery → EV | 2 | S2 / S4 synchronous | EV-current loop → L2 current loop |
| 5 PV + battery → EV | 3 | S1, then S2+S3 | MPPT on S1; S2/S3 regulate the EV current (C1 power sharing) |
| 6 PV → electrolyzer | — | S1, S4/S2 sync | Battery acts as DC-bus slack |
| 0 Idle / curtail | — | none | — |

Surplus PV power goes to the electrolyzer if it is available (claim 2). Otherwise the MPPT moves to a constant-power point to the right of the MPP, which curtails the surplus (claim 3).

**Fuzzy EMS**: Mamdani FIS, 5 × 5 rules.

* Inputs: Pnet (NB … PB) and SOC (VL … VH).
* Output: battery power command, −1 to +1 per unit of 180 W (positive charges, negative discharges).
* Hard limits: SOC 20–90 %. A 20 W PV threshold with hysteresis and a 20 ms dwell time apply, as in the paper.

## Expected results (from the verified simulation)

| Scenario / time | Mode | P_PV | P_bat (+dis) | P_EV | P_elz | V_bus |
|---|---|---|---|---|---|---|
| A 0–0.5 s, 1000 W/m², EV 150 W | 3 | 244.6 | −81 | 150.0 | 0 | 48.7 |
| A 0.5–1.0 s, 400 W/m² | 5 | 91.0 | +61 | 144.4 | 0 | 48.7 |
| A 1.0–1.5 s, 50 W/m² | 4 | 0 | +150 | 148.0 | 0 | 48.7 |
| A 1.5–2.0 s, EV unplugged | 2 | 244.6 | −153 | 0 | 77 | 48.0 |
| A 2.0–2.5 s, EV 100 W, no electrolyzer | 3 | 244.6 | −130 | 100.0 | 0 | 48.6 |
| B 0–0.5 s, battery full, electrolyzer on | 1 | 244.3 | 0 | 150.5 | 82.5 (0.31 NL/min H₂) | 48.7 |
| B 0.5–1.0 s, electrolyzer off | 1 (82 W curtailed) | 156.4 | 0 | 150.0 | 0 | 48.7 |
| B 1.0–1.5 s, EV unplugged, electrolyzer on | 6 | 158.2 | ≈0 | 0 | 150 | 48.0 |
| B 1.5–2.0 s, nothing to supply | 0 (all curtailed) | 0 | 0 | 0 | 0 | — |
| B 2.0–2.5 s, 500 W/m², EV 150 W | 5 | 115.9 | +42 | 150.0 | 0 | 48.7 |

All power values are in W and V_bus is in V. The MPPT reaches about 99.9 % of the available PV power, and the EV current tracks its reference in every mode.

## Verification

This environment has no MATLAB. To check the code anyway:

* The exact `tpc_*.m` files were run in GNU Octave with the same multi-rate schedule the Simulink model uses, in all six modes.
* The results were compared with a line-by-line port used for the 2.5 s runs. They agree to better than 1e-7.

The Simulink build script itself was **not** executed. If R2026b reports an error while building, send the message and it can be fixed quickly.

## Notes and limitations

* **Mode 5 limit (structural).** Eq. (18) with d1 ≥ 0 limits the battery's share when it assists PV: P_bat ≤ (V_bus − V_PV)/V_PV × P_PV. The EMS checks this limit and picks mode 4 when the battery alone serves the EV better. In scenario A at 400 W/m² the EV therefore gets 144 W instead of 150 W.
* **Short time scale.** Battery SOCs barely change in 2.5 s. SOC-dependent behaviour is therefore shown by starting at different SOCs (scenario A: 60 %, scenario B: 92 %).
* **Idealised components.** MOSFETs are ideal switches with Ron and a body diode; diodes are piecewise-linear; the electrolyzer is a power-controlled DC load with a simple stack V–I model. There is no dead time, and no switching or thermal losses beyond conduction drops.
* **Added parts.** A 100 µF PV input capacitor is added for MPPT. It is not in the paper's prototype.
