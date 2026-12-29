# Automatic IFS Colour Matching

Loaded-slot mode prefers the requested material type, then the nearest
Oklab colour. When no loaded slot has the requested type, the existing
fallback to any loaded type remains. Fixed mode, explicit IFS_MAP_TOOL
commands, auto-refill and filament-swap movement are not changed.

The joint assignment is a preference, not a uniqueness requirement. For
each used physical tool, it may select an alternative only if its Oklab
distance is at most 0.02 above that tool's nearest eligible slot. If no
complete distinct-slot assignment satisfies every tool's bound, keep the
individual nearest matches, including sharing a slot. The existing
print-start console warning reports different filaments sharing a slot.

The 0.02 budget follows the deltaEOK JND scale used by
[CSS Color 4](https://www.w3.org/TR/css-color-4/#binsearch). It bounds the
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
| #F5F5F5, #F6F6F6 | #F0F0F0, #F8F8F8 | May use distinct nearby grays |
| Original pale magenta/yellow/light cyan/white palette | Magenta/yellow/cyan/white | All four intended slots |

Run the host tests from the repository root:

```sh
cargo test --locked --manifest-path rust/Cargo.toml -p kiln-host
```

`data/ifs-matching.json` contains the mapping cases for this policy and can
also be used for the Python port. The Rust tests additionally exercise the
distance budget, material constraints and explicit overrides at print start.
