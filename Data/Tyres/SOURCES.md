# Tyre coefficient sources

| File | Source | Licence |
|---|---|---|
| `MagicFormula61_Paramerters.tir` | MFeval 4.0 example (`doc/examples/`), as shipped in [mathworks/Simscape-Vehicle-Templates](https://github.com/mathworks/Simscape-Vehicle-Templates) `Libraries/Vehicle/Tire/MFEval/MFeval_4p0/`. MF 6.1 (FITTYP 61), 255/55 R20, 260 kPa, FNOMIN 6752 N. Unmodified (the misspelt name is the original). | BSD-3-Clause, © Marco Furlan Tassara (MFeval) |

The per-axle hero-car files (front 235/40 ZR19, rear 295/35 ZR20, the sizes in `Data/Vehicles/porsche_911_carrera_992_2.json`) are derived from this baseline: dimensions and FNOMIN rescaled, then λ factors tuned against the cited skidpad and braking targets. See `Docs/Physics/04-tyres.md`.
