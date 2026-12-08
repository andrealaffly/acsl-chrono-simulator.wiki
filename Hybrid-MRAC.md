# Hybrid MRAC: Formulations 1 and 2

Hybrid MRAC combines continuous adaptive dynamics with discrete events. A physical event may change a plant mode or state. A controller-generated event may reset an internal reference model while the physical vehicle remains continuous.

This project uses **two distinct formulations**. **Formulation 1** is developed in the 2023 paper [H23] and uses accumulated jump energy and a convergent series. **Formulation 2** is drawn from the adaptive-control book and underlies the NMPC–MRAC manuscript under review.

## Computational cost, tuning, and further reading

Chapter 9 of *Robust Adaptive Systems* is the book reference for **Formulation 2**. **§9.10, “Computational Cost of Hybrid Adaptive Control Systems,”** distinguishes work at each continuous-flow update from the additional work at a reset. Sections 9.10.2–9.10.4 treat classical, two-layer, and robust hybrid MRAC. Section 9.10.6 compares the costs across architectures.

**§9.11, “Tuning Guidelines,”** begins with a preliminary procedure (§9.11.1), then treats classical (§9.11.2), two-layer (§9.11.3), and robust (§9.11.4) hybrid MRAC. Section 9.4.5 addresses plant-reset detection with nonzero latency. For **Formulation 1**, the energy-decrement sequence and reset rule come from §5 of the [2023 paper](https://doi.org/10.1002/acs.3631).

For additional reading, Chapter 3 (§3.9) covers nominal MRAC tuning, Chapter 4 (§4.10) covers robust modifications, and Chapter 7 (§7.10.1) covers two-layer tuning. Section 9.13 gives the hybrid chapter’s recommended literature. The companion examples show physical impacts and a two-layer hybrid controller. [Hybrid adaptive control slides](https://adaptiveexamples.com/downloads/slides/ch09/Lecture09_Slides.pdf) · [Bouncing pendulum](https://adaptiveexamples.com/#ch09/pendulum_hard_stops) · [Two-layer mass–spring–damper](https://adaptiveexamples.com/#ch09/mass_spring_damper).

## 1. Choose the relevant formulation

| Feature | Formulation 1 | Formulation 2 |
|---|---|---|
| Main reference | L’Afflitto, “Model reference adaptive control for nonlinear time-varying hybrid dynamical systems” [H23] | L’Afflitto, _Robust Adaptive Systems_ [B], Chapter 9; NMPC–MRAC manuscript [M] |
| Detailed module | [Formulation 1](Hybrid-MRAC-Formulation-1) | [Formulation 2](Hybrid-MRAC-Formulation-2) |
| Basic reset objective | Schedule additional reference resets using flow dissipation and jump history. | Make the weighted error energy nonincreasing at synchronized plant/reference resets. |
| Reset amount | An energy decrement $s_j>0$ selected from a summable sequence. | A chosen contraction factor $0\leq\rho\leq1$. |
| Typical relation | $E^+=E^--s_j$ at a reference-only reset. | $E^+=\rho^2E^-$. |
| Input-effectiveness model | Known input matrices $B_i$ in the paper's error model; no separate unknown $\Lambda$ in that formulation. | Known $B_i$ and unknown common positive diagonal $\Lambda$. |
| Plant reset information | Section 5.1 of [H23] declares the error reset map known; plant reset times are observed. | Formulation 2 permits unknown reset maps with accessible notifications and post-reset measurements. |
| Robust residuals | The cited paper's basic MRAC result addresses matched and parametric uncertainties. | The projected version includes bounded residual disturbances. |
| Associated simulator choice | `tailsitter` + `mrac_hybrid`: a series-based translational reference-reset implementation. | `quadm` + `nmpc_hybrid`: contraction-based translational reference resets with NMPC baselines. |

The simulator mappings describe the architecture of the documented revision. A mathematical guarantee also requires the particular gains, event handling, numerical implementation, and physical interconnection to satisfy that formulation's hypotheses.

## 2. What a reference reset changes

Let $e^-=x^--x_{\mathrm{ref}}^-$. For a reference-only event in a fixed metric, choose

$$
x^+=x^-,
\qquad
x_{\mathrm{ref}}^+=x^--\rho e^-,
\qquad
\widehat K^+=\widehat K^-.
$$

Then

$$
e^+=\rho e^-.
$$

The internal reference moves toward the current plant state. The vehicle does not teleport, and its error relative to the user's requested trajectory does not decrease instantaneously just because the internal target moved. The reset changes subsequent control action and reference evolution.

With different pre- and post-event metrics, use the compatible map

$$
e^+=\rho P_+^{-1/2}P_-^{1/2}e^-.
$$

It yields

$$
(e^+)^\top P_+e^+=\rho^2(e^-)^\top P_-e^-.
$$

This is contraction in a weighted metric. The Euclidean error norm need not contract by the same factor when the metric changes.

## 3. How the two reset amounts are related

Write $E^-=(e^-)^\top P_-e^->0$. At a reference-only event, the Formulation 1 decrement $0<s_j<E^-$ corresponds algebraically to

$$
\rho_j=\sqrt{1-\frac{s_j}{E^-}}.
$$

The reset maps can therefore share a geometric form. Their **event schedules and proof conditions remain different**. A fixed $\rho$ chosen at threshold crossings does not, by itself, reproduce the cumulative-energy trigger or summability construction of Formulation 1.

## 4. Distinguish three event types

| Event | Physical state | Reference state | Adaptive gains | Held NMPC input |
|---|---|---|---|---|
| Ordinary NMPC sample | Continuous | Continuous | Retained | Updated if a new command is accepted |
| Reference-only reset | Continuous | Reset | Retained in these constructions | Updated only according to the solve schedule |
| Physical plant reset | May jump or change mode | Synchronized reset in Formulation 2 | Retained | Held or recomputed according to the specified event order |

Periodic NMPC updates make the controller a sampled-data hybrid system, but they are not physical plant resets and do not automatically trigger a reference jump.

## 5. Compare hybrid controllers fairly

Record three trajectories: the plant, the internal reference, and the user request. For every reset, record its type, time, mode, pre-event and post-event reference, and weighted error energy.

For `quadm` + `nmpc_hybrid`, examine the position-error trigger, contraction factor, dwell time, and the separate NMPC update times. For `tailsitter` + `mrac_hybrid`, examine the series index and the accumulated-error quantities used by its reset mechanism. Do not compare the two implementations only by counting resets: each event is generated for a different reason.

Use [Formulation 1](Hybrid-MRAC-Formulation-1) for the original series-based mechanism and [Formulation 2](Hybrid-MRAC-Formulation-2) for the formulation coupled to NMPC. Full citations are in [Reading material](Reading-Material).

## Technical details

For the controller implementations and shared reset helpers, see the [C++ controller index](Cpp-Headers-Reference#controller-source-index), [utility headers](Cpp-Headers-Reference#shared-utility-headers), and [source implementation map](Cpp-Source-Reference).

