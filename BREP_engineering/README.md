# BREP_engineering

Engineering dimensions and formulas for CAD and manufacturing features. The crate has
no library dependencies and can be used independently of the modeling kernel.

| Module | Coverage | *Machinery's Handbook*, 27th ed. |
| --- | --- | --- |
| `drills` | 187 number, letter and fractional inch designations, diameter matching and drill point height | pp. 857–858, 2525 |
| `drives` | Open and crossed belt lengths and wrap angles, speed ratios, and roller-chain length and centre distance | pp. 2388–2389, 2457 |
| `fits` | IT5–IT14 tolerance widths over 13 diameter bands through 500 mm and H7/g6, H7/h6, and H7/k6 limits through 120 mm | pp. 667–673 |
| `gears` | ISO 53 type A basic rack, pitch conversions, and catalogs for roller chains, splines, and timing pulleys | pp. 2035–2036, 2121–2123 |
| `holes` | ISO 273 fine, medium, and coarse clearance holes for selected sizes from M1.6 through M24 | Clearance-hole methods on pp. 1938–1939 |
| `keys` | 20 DIN 6885-1 key cross-sections and shaft and hub groove depths for nominal shaft diameters over 6 mm through 230 mm | Key and keyseat conventions on pp. 2363, 2381–2382 |
| `machining` | Spindle speed, feeds, machining time, drilling, milling and turning removal rates, and spindle power | pp. 1016–1017 and CD p. 3042 |
| `mechanics` | Section properties, beam bending and deflection, and torsional shear in circular shafts | pp. 236–250, 260–272 |
| `metrology` | Sine-bar setup, legacy N1–N12 Ra grades, and sampled Ra, Rq and total height | pp. 695–697, 726–729 |
| `pipes` | 18 ASME B36.10 steel pipe sizes in schedules 40 and 80, with bore and mass per length | pp. 2526–2529 |
| `sheet_metal` | K-factor bend allowance, outside setback, and bend deduction | pp. 1337–1340 |
| `springs` | Round-wire compression spring rate, load, deflection, Wahl-corrected stress, and energy | pp. 320–324 |
| `tapers` | Morse MT0–MT7, Jarno 2–20, taper ratio, and half-angle | pp. 926–928 |
| `threads` | Selected metric coarse, UNC, and UNF cutting tap drills, metric basic dimensions and tensile stress area, and 60° three-wire measurement | pp. 1783–1784, 1934, 1937 |

Catalog lengths use millimetres unless a method names inches. Fit deviations use
micrometres. Formula names and documentation give units and assumptions.

The crate APIs can be called directly. For example, this looks up the smallest
catalog drill at least 5.1 mm, then looks up the zone width for a 25 mm IT7 dimension.

~~~rust
use brep_engineering::{
    drills::{match_inch_drill, DrillMatch, InchDrill},
    fits::standard_tolerance_um,
};

assert_eq!(match_inch_drill(5.1, DrillMatch::AtLeast), Some(InchDrill::Number(7)));
assert_eq!(standard_tolerance_um(25.0, 7), Some(21));
~~~

### Additional references

The clearance catalog uses ISO 273 fine, medium, and coarse series.
[ISO 273 summary](https://committee.iso.org/cms/live/live/en/sites/isoorg/contents/data/standard/00/41/4183.html?browse=tc)
[Alstom clearance diameter reference](https://www.alstom.com/sites/alstom.com/files/2021/03/25/DTRF%20150210%20N%20EN%20Fastened%20Assemblies%20Design.pdf#page=9)

Tolerance widths, parallel key dimensions, and pipe schedules follow their
respective standards.
[ISO 286 tolerance widths](https://www.elesa-ganter.com/siteassets/technical_annex/DIN_ISO_286_ISO_Fundamental_Tolerances.pdf)
[DIN 6885-1 key dimensions](https://mechahandbook.com/en/tools/standard-components/keys/parallel-key/)
[ASME B36.10 pipe dimensions](https://www.skfitting.com/en/standard-hub/asme-b36-10-pipe-dimensions/)

The formula references cover metric thread dimensions, measurement wires,
machining feeds, belt geometry, sheet-metal bends, and spring stress.
[ISO 724 formulas](https://standards.iteh.ai/catalog/standards/iso/e95db92c-4080-4105-9dd6-5d42b9923765/iso-prf-724)
[Pratt & Whitney thread measuring wires](https://www.prattandwhitney.com/Calibrating_Thread_Measuring_Wires_60_degree_threads_/)
[Sandvik Coromant milling formulas](https://www.sandvik.coromant.com/da-dk/knowledge/machining-formulas-definitions/milling-formulas-definitions)
[Jönköping University belt geometry](https://mechanics.ju.se/MachineElements/belts.html)
[Autodesk bend calculations](https://www.autodesk.com/akn-aknsite-article-attachments/8ca65522-d3ea-4478-8de6-0a86eba6d64c.pdf)
[Compression spring formulas](https://amesweb.info/MechanicalSprings/compression-spring-formulas.aspx)
[Legacy Ra grade values](https://www.an-engineering.co.uk/surface-finish-grades/)

## Licence

In plain words: the crates are free to use as they are, including in a commercial project. If you
fix or change something in the kernel, send the change back as a pull request to
[github.com/mmiscool/next.BREP.io_RUST_BREP_KERNEL](https://github.com/mmiscool/next.BREP.io_RUST_BREP_KERNEL). If you do not want to share your
changes, buy a commercial licence from [Autodrop3d LLC](https://autodrop3d.com); with it you never
have to share your code back.

The exact terms are in `LICENSE.md`, shipped in the crate (`license-file` in the manifest) and at
[LICENSE.md](https://github.com/mmiscool/next.BREP.io_RUST_BREP_KERNEL/blob/master/LICENSE.md); if this summary and the file ever differ, the file wins.
