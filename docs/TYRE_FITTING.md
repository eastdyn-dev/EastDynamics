# Tyre fitting

EastDynamics fits PAC2002 (Magic Formula) tyre models to steady-state test data: the Tyres page (Tyres in the model browser) > **Fit from data...**, or
`EastDynamicsCli fit-tyre`. The fit uses the app's own PAC2002 equations (`src/Tyres/Pac2002.cs`), so the fitted file
reproduces the data through exactly the model every simulation runs. The fitter was written for EastDynamics from the
published equations and is MIT like the rest of the app.

## Data

- **Formats:** MATLAB `.mat` (level 5, one column vector per channel, units from a `channel` struct with `name` and `units`
  cell arrays) or delimited text (comma, tab, semicolon or spaces) with a row of channel names and, under it, a row of units.
  Title lines above the names are skipped.
- **Channels:** `FZ` and `FY` or `FX` are required; `SA`, `IA`, `MZ`, `P`, `V`, `ET` and a slip ratio (`KAPPA`,
  `SLIP_RATIO`, `SL`, then `SR`) are used when present.
- **Units** come from the file. An unknown unit stops the import with a message rather than a guess. Without a units row, SI
  is assumed and the angle unit is read from the range of the values, and the import says so.
- **Axes:** data recorded with z down (negative vertical load, SAE style) is converted to z up by changing the sign of Fz, Fy
  and Mz. Slip angle, slip ratio and inclination keep their sign. The app detects the orientation of any fit itself.
- **Slip ratio:** a slip ratio channel with implausible values (a free-rolling wheel often reads -1) is ignored, so cornering
  data is read as pure lateral. `SL` (from the effective rolling radius, zero slip gives zero Fx) is preferred over `SR`.
- Test data stays on your computer: only the fitted `.tir` goes into the project. Data from a tyre test consortium is for its
  members; do not commit it anywhere public (the `guard` test checks the app carries none).

## Steady states

The machine holds load, inclination and pressure at set levels while it sweeps slip. The set levels are found as peaks in
the density of each channel, and samples between levels (ramps, settling) are dropped. Inside each condition the sweep is
averaged in narrow slip bins (0.25 deg, 0.004 slip ratio), which removes noise and averages the up and down sweeps, so
hysteresis does not bias the fit. Points are pure lateral (slip ratio near zero), pure longitudinal (slip angle near zero)
or combined. A sweep only counts if it reaches +-4 deg of slip angle or spans 0.08 of slip ratio, so the zero-slip crossings
of other runs are not taken for pure-slip data. PAC2002 has no pressure terms: one pressure is fitted at a time (the one with
the most data, or the one you pick). Runs that repeat sweeps at other road speeds are fitted at one speed too (the one
with the most data).

## Fit

Stages, each on the data it needs: pure Fy (first at zero inclination, then everything), Mz with Fy held, pure Fx, then
combined slip (Fx reduced by slip angle, Fy reduced by slip ratio). Each stage is a bounded Levenberg-Marquardt least-squares
fit (`LevenbergMarquardt.cs`) from data-based start values plus several perturbed starts, run in parallel; the best is kept.
Residuals are force / Fz (moment / (Fz R0)) so every load counts the same.

Coefficients the data cannot determine are held at neutral values and listed in the report: load terms with one load level,
camber terms with one inclination, second-order load terms with fewer than three loads, and the |inclination| aligning term
when every inclination has the same sign. Coefficients that end on a bound or have a standard error larger than their value
are flagged. FNOMIN is the tested load nearest the middle of the tested range (or yours).

The written file is a complete PAC2002 file: every coefficient (fitted or held) is written so nothing stale survives from an
earlier file, every scaling factor is 1, the ranges (FZMIN, ALPMAX, ...) come from the data, and dimensions and vertical
stiffness are copied from the current tyre file. The file is read back and checked: it must reproduce the fit errors and,
where Fx and combined slip were fitted, pass the app's own checks for them.

## Validation

`EastLapTests tyrefit` (in CI) generates test-machine-like runs from a made-up tyre (z-down axes, degrees and kph, load steps
with ramps, sweeps with hysteresis, noise, a second pressure, a free-rolling slip ratio of -1), fits them and checks that
the curves come back within a few percent and the main coefficients within 2 to 3 %. It also checks the solver (Rosenbrock,
bounds, standard errors), the level finder, unit and axis conversion and the `.mat` reader. `EastLapTests tyrefit-data <dir>`
writes the made-up runs so you can try the fitter without any real data.

## Command line

```
EastDynamicsCli fit-tyre cornering.mat drivebrake.mat --tir out.tir [--template current.tir] [--fnomin 650]
    [--radius 0.2045] [--pressure 83] [--no-combined] [--compare other.tir] [--report]
```

`--compare` reports another file's RMS error on the same points (trying both axis conventions), to compare with an existing
fit. `--report` prints the fit report to stderr; the JSON result goes to stdout or `--out`.
