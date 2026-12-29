//! Perceptual colour costs and bounded joint assignment for loaded-slot
//! mapping. Auto-refill deliberately keeps its existing matching policy.

// Extra error allowed over each tool's nearest eligible slot. 0.02 is the
// deltaEOK JND scale used in CSS Color 4; this is an assignment budget, not
// a claim about measured filament colours or invisible printed differences.
// https://www.w3.org/TR/css-color-4/#binsearch
const MAX_EXTRA_DISTANCE: f64 = 0.02;

#[optimize(size)]
pub(super) fn color_oklab(rgb: (i64, i64, i64)) -> [f64; 3] {
    // Public-domain matrices: https://bottosson.github.io/posts/oklab/
    let linear = |x: i64| {
        let x = x as f64 / 255.;
        if x <= 0.04045 { x / 12.92 } else { ((x + 0.055) / 1.055).powf(2.4) }
    };
    let (r, g, b) = (linear(rgb.0), linear(rgb.1), linear(rgb.2));
    let l = (0.4122214708 * r + 0.5363325363 * g + 0.0514459929 * b).powf(1. / 3.);
    let m = (0.2119034982 * r + 0.6806995451 * g + 0.1073969566 * b).powf(1. / 3.);
    let s = (0.0883024619 * r + 0.2817188376 * g + 0.6299787005 * b).powf(1. / 3.);
    [
        0.2104542553 * l + 0.7936177850 * m - 0.0040720468 * s,
        1.9779984951 * l - 2.4285922050 * m + 0.4505937099 * s,
        0.0259040371 * l + 0.7827717662 * m - 0.8086757660 * s,
    ]
}

// How much a difference in hue or saturation (a, b) counts next to one in
// lightness. Plain Oklab (1) takes a wrong hue of the right lightness when no
// loaded colour is close: sky blue for green, dark green for dark red.
const HUE_WEIGHT: f64 = 1.5;

/// Distance of two color_oklab values; ifs.py's slot_costs does the same
/// float operations in the same order.
#[optimize(size)]
pub(super) fn color_difference(x: [f64; 3], y: [f64; 3]) -> f64 {
    let (dl, da, db) = (x[0] - y[0], HUE_WEIGHT * (x[1] - y[1]), HUE_WEIGHT * (x[2] - y[2]));
    (dl * dl + da * da + db * db).sqrt()
}

/// Prefer distinct slots only when every tool stays close to its own best
/// match. None means keep the nearest individual matches, including sharing.
#[optimize(size)]
pub(super) fn bounded_assignment(costs: &[Vec<f64>]) -> Option<Vec<usize>> {
    let bounded: Vec<Vec<f64>> = costs.iter().map(|row| {
        let nearest = row.iter().copied().fold(f64::INFINITY, f64::min);
        row.iter().map(|&cost| {
            if cost <= nearest + MAX_EXTRA_DISTANCE { cost } else { f64::INFINITY }
        }).collect()
    }).collect();
    minimum_assignment(&bounded)
}

/// Minimum-cost distinct column per row, or None if impossible.
/// Rectangular Hungarian algorithm, O(rows^2 * columns), at most 16 tools.
/// Infinite cost forbids a material mismatch; ascending columns break ties.
#[optimize(size)]
fn minimum_assignment(costs: &[Vec<f64>]) -> Option<Vec<usize>> {
    let n = costs.len();
    if n == 0 {
        return Some(vec![]);
    }
    let m = costs[0].len();
    if n > m {
        return None;
    }
    let (mut u, mut v) = (vec![0.; n + 1], vec![0.; m + 1]);
    let (mut p, mut way) = (vec![0; m + 1], vec![0; m + 1]);
    for i in 1..=n {
        p[0] = i;
        let mut j0 = 0;
        let (mut best, mut visited) = (vec![f64::INFINITY; m + 1], vec![false; m + 1]);
        loop {
            visited[j0] = true;
            let (i0, mut delta, mut j1) = (p[j0], f64::INFINITY, 0);
            for j in 1..=m {
                if visited[j] {
                    continue;
                }
                let cur = costs[i0 - 1][j - 1] - u[i0] - v[j];
                if cur < best[j] {
                    best[j] = cur;
                    way[j] = j0;
                }
                if best[j] < delta {
                    delta = best[j];
                    j1 = j;
                }
            }
            if !delta.is_finite() {
                return None;
            }
            for j in 0..=m {
                if visited[j] {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    best[j] -= delta;
                }
            }
            j0 = j1;
            if p[j0] == 0 {
                break;
            }
        }
        while j0 != 0 {
            let j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        }
    }
    let mut result = vec![0; n];
    for j in 1..=m {
        if p[j] != 0 {
            result[p[j] - 1] = j - 1;
        }
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[optimize(size)]
    fn oklab_reference_values() {
        for (rgb, expected) in [
            ((0, 0, 0), [0., 0., 0.]),
            ((255, 255, 255), [1., 0., 0.]),
            ((255, 0, 0), [0.62795536, 0.22486306, 0.12584630]),
            ((0, 255, 0), [0.86643961, -0.23388757, 0.17949848]),
            ((0, 0, 255), [0.45201372, -0.03245698, -0.31152815]),
        ] {
            for (got, want) in color_oklab(rgb).into_iter().zip(expected) {
                assert!((got - want).abs() < 5e-8, "{rgb:?}: {got} != {want}");
            }
        }
    }

    #[optimize(size)]
    fn brute_cost(costs: &[Vec<f64>], row: usize, used: usize) -> f64 {
        if row == costs.len() {
            return 0.;
        }
        (0..costs[row].len()).filter(|&j| used & (1 << j) == 0)
            .map(|j| costs[row][j] + brute_cost(costs, row + 1, used | (1 << j)))
            .fold(f64::INFINITY, f64::min)
    }

    #[test]
    #[optimize(size)]
    fn assignment_matches_exhaustive_search() {
        assert_eq!(minimum_assignment(&[]), Some(vec![]));
        assert_eq!(minimum_assignment(&[vec![]]), None);
        assert_eq!(minimum_assignment(&[vec![1.], vec![1.]]), None);
        let mut seed = 127u64;
        let mut next = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1);
            seed >> 32
        };
        for _ in 0..400 {
            let (n, m) = (next() as usize % 4 + 1, next() as usize % 6 + 1);
            let costs: Vec<Vec<f64>> = (0..n).map(|_| (0..m).map(|_| {
                if next() % 5 == 0 { f64::INFINITY } else { (next() % 100) as f64 / 37. }
            }).collect()).collect();
            let optimum = brute_cost(&costs, 0, 0);
            match minimum_assignment(&costs) {
                None => assert!(optimum.is_infinite()),
                Some(assignment) => {
                    let unique: std::collections::HashSet<_> = assignment.iter().collect();
                    assert_eq!(unique.len(), n);
                    let got: f64 = assignment.iter().enumerate().map(|(i, &j)| costs[i][j]).sum();
                    assert!((got - optimum).abs() < 1e-10, "{costs:?}: {got} != {optimum}");
                }
            }
        }
    }

    #[test]
    #[optimize(size)]
    fn hue_counts_more_than_lightness() {
        assert!((color_difference([0.5, 0.1, 0.1], [0.3, 0.1, 0.1]) - 0.2).abs() < 1e-15);
        assert!((color_difference([0.5, 0.1, 0.1], [0.5, 0.3, 0.1]) - 0.3).abs() < 1e-15);
        assert!((color_difference([0.5, 0.1, 0.1], [0.5, 0.1, -0.1]) - 0.3).abs() < 1e-15);
    }

    #[test]
    #[optimize(size)]
    fn assignment_ties_are_deterministic() {
        assert_eq!(minimum_assignment(&vec![vec![0.; 16]; 16]), Some((0..16).collect()));
    }

    #[test]
    #[optimize(size)]
    fn joint_assignment_only_uses_nearby_alternatives() {
        assert_eq!(bounded_assignment(&[]), Some(vec![]));
        assert_eq!(bounded_assignment(&[vec![]]), None);
        assert_eq!(bounded_assignment(&[vec![0., 0.01], vec![0., 0.01]]), Some(vec![0, 1]));
        assert_eq!(bounded_assignment(&[vec![0., 0.6], vec![0.03, 0.61]]), None);
        assert_eq!(bounded_assignment(&[vec![0., f64::INFINITY], vec![f64::INFINITY, 0.]]), Some(vec![0, 1]));
    }

    #[test]
    #[optimize(size)]
    fn extra_distance_budget_is_inclusive() {
        assert_eq!(bounded_assignment(&[vec![0., MAX_EXTRA_DISTANCE], vec![0., MAX_EXTRA_DISTANCE]]), Some(vec![0, 1]));
        let outside = MAX_EXTRA_DISTANCE + 1e-6;
        assert_eq!(bounded_assignment(&[vec![0., outside], vec![0., outside]]), None);
        assert_eq!(bounded_assignment(&[vec![0.5, 0.51], vec![0.5, 0.51]]), Some(vec![0, 1]));
    }
}
