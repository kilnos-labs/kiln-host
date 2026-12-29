# Automatic IFS Colour Matching

Loaded-slot mode prefers the requested material type, then the nearest
colour in Oklab, where a difference in hue or saturation (a, b) counts 1.5
times one in lightness (L). When no loaded slot has the requested type, the existing
fallback to any loaded type remains. Fixed mode, explicit IFS_MAP_TOOL
commands, auto-refill and filament-swap movement are not changed.

The joint assignment is a preference, not a uniqueness requirement. For
each used physical tool, it may select an alternative only if its Oklab
distance is at most 0.02 above that tool's nearest eligible slot. If no
complete distinct-slot assignment satisfies every tool's bound, keep the
individual nearest matches, including sharing a slot. The existing
print-start console warning reports different filaments sharing a slot.

The weight 1.5 is for the case that no loaded colour is close: plain Oklab
then takes a slot of the right lightness and a wrong hue, sky blue for green
or dark green for dark red. Over all pairs of 47 common filament colours
as the loaded ones it came closest to CIEDE2000 (1, 1.5, 2, 2.5 and 3 tried).

The 0.02 budget follows the deltaEOK JND scale used by
[CSS Color 4](https://www.w3.org/TR/css-color-4/#binsearch), which is not
weighted: a difference in lightness alone may be one JND, one in hue or
saturation alone two thirds of it. It bounds the
increase in matching error, not the distance between the two loaded
colours. It is not a claim about measured filament colours or a guarantee
that printed differences will be invisible.

Identical known material/colour requests may share a slot without invoking
the distinct-slot preference. Unused tools and virtual mixture definitions
beyond the physical IFS tool count do not reserve slots. Unknown colours
keep their existing no-preference cost.

Regression examples, all PLA:

| Requested colours | Loaded slots | Result |
| --- | --- | --- |
| White, very light gray (#F5F5F5) | White, blue | Both use white |
| Red, dark red (#8B0000) | Red, green | Both use red |
| Green (#00AE42) | Bright green (#00FF00), sky blue (#56B7E6) | Bright green |
| Dark red (#8B0000) | Red, dark green (#164B35) | Red |
| Red (#C12E1F) | Black, bright green | Black |
| #F5F5F5, #F6F6F6 | #F0F0F0, #F8F8F8 | May use distinct nearby grays |
| Original pale magenta/yellow/light cyan/white palette | Magenta/yellow/cyan/white | All four intended slots |

Run the host tests from the repository root:

```sh
cargo test --locked --manifest-path rust/Cargo.toml -p kiln-host
```

`data/ifs-matching.json` contains the mapping cases for this policy, shared
with the Python side in Kiln OS (`klipper/ad5x/extras/ifs.py`,
`tools/test_ifs_matching.py`). The Rust tests additionally exercise the
distance budget, material constraints and explicit overrides at print start.
