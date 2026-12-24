//! Fill-reducing symmetric order for the sparse LU: approximate minimum degree on the quotient graph of the pattern
//! of `A + Aᵀ` (the algorithm of Amestoy, Davis and Duff, "An approximate minimum degree ordering algorithm", SIAM J.
//! Matrix Anal. Appl. 17, 1996), written for this crate. It takes the place of the COLAMD column order of Eigen's
//! `SparseLU`, which Chrono's `ChSolverSparseLU` uses.
//!
//! The order only changes the fill of the factors, never the solution beyond rounding. Variables with identical rows
//! (the coordinates of one node) are merged before the elimination starts, indistinguishable variables are merged
//! while it runs (mass elimination), elements whose variables lie in the newest element are absorbed, and rows
//! denser than `max(16, 10 √n)` are ordered last, in their input order.
use crate::linear::LinearError;
use std::collections::{BTreeSet, HashMap};

/// Quotient graph state of one variable or element.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Kind {
    Variable,
    Element,
    /// A variable merged into another supervariable, or an element absorbed into a newer one.
    Gone,
}

/// The order of the symmetric pattern of the coordinate list `entries` (zero-based rows and columns below `n`;
/// diagonal and repeated entries are allowed and ignored). Returns `position`, where `position[i]` is the new place
/// of variable `i`: the convention of [`super::DirectSolver::analyze_ordered`]. The result depends only on the
/// pattern, never on the values or the order of the entries.
pub fn minimum_degree_order(
    n: usize,
    entries: impl IntoIterator<Item = (usize, usize)>,
) -> Result<Vec<usize>, LinearError> {
    order_and_fill(n, entries, &[]).map(|(position, _)| position)
}

/// [`minimum_degree_order`] and the number of strictly lower entries of the Cholesky factor of the pattern in that
/// order (exact without dense rows, which add only their own triangle): the fill of each triangle of an LU whose
/// pivots stay on the diagonal.
///
/// A variable `i` with `deferred[i]` (a zero diagonal, as the constraint rows of a saddle point system have; an empty
/// slice defers none) waits until every neighbour that is not deferred or dense is eliminated. Its diagonal entry has
/// then received the fill `-cᵀ K⁻¹ c` of those neighbours, so the diagonal pivot of the order stays usable. Taken
/// early, as its small degree suggests, it has no diagonal pivot: the pivot moves off the diagonal and every later
/// column of its neighbours loses the order.
pub(super) fn order_and_fill(
    n: usize,
    entries: impl IntoIterator<Item = (usize, usize)>,
    deferred: &[bool],
) -> Result<(Vec<usize>, usize), LinearError> {
    if !deferred.is_empty() && deferred.len() != n {
        return Err(LinearError::InvalidInput);
    }
    let mut neighbours: Vec<Vec<usize>> = vec![Vec::new(); n];
    for (i, j) in entries {
        if i >= n || j >= n {
            return Err(LinearError::InvalidEntry);
        }
        if i != j {
            neighbours[i].push(j);
            neighbours[j].push(i);
        }
    }
    for list in &mut neighbours {
        list.sort_unstable();
        list.dedup();
    }
    let (sequence, fill) = eliminate(n, neighbours, deferred);
    let mut position = vec![0; n];
    for (k, &i) in sequence.iter().enumerate() {
        position[i] = k;
    }
    Ok((position, fill))
}

/// The elimination sequence of the graph `neighbours` (sorted, without self loops, symmetric) and the strictly lower
/// fill of its Cholesky factor: each new element is the exact pattern of the columns of its supervariable.
fn eliminate(n: usize, mut neighbours: Vec<Vec<usize>>, deferred: &[bool]) -> (Vec<usize>, usize) {
    let is_deferred = |i: usize| deferred.get(i).copied().unwrap_or(false);
    let mut fill = 0usize;
    let dense = 16usize.max((10. * (n as f64).sqrt()) as usize);
    let mut sequence = Vec::with_capacity(n);
    let mut kind = vec![Kind::Variable; n];
    let mut weight = vec![1usize; n];
    let mut members: Vec<Vec<usize>> = vec![Vec::new(); n];
    // Dense rows leave the graph and go last.
    let mut last = Vec::new();
    for i in 0..n {
        if neighbours[i].len() > dense {
            kind[i] = Kind::Gone;
            weight[i] = 0;
            last.push(i);
        }
    }
    if !last.is_empty() {
        for list in &mut neighbours {
            list.retain(|&j| kind[j] == Kind::Variable);
        }
    }
    // Merge variables with identical closed neighbourhoods (the coordinates of one node).
    let mut groups: HashMap<u64, Vec<usize>> = HashMap::new();
    for i in 0..n {
        if kind[i] != Kind::Variable {
            continue;
        }
        let mut hash = i as u64;
        for &j in &neighbours[i] {
            hash = hash.wrapping_add(j as u64);
        }
        groups.entry(hash).or_default().push(i);
    }
    let mut keys: Vec<u64> = groups.keys().copied().collect();
    keys.sort_unstable();
    for key in keys {
        let group = &groups[&key];
        for (a, &i) in group.iter().enumerate() {
            if kind[i] != Kind::Variable {
                continue;
            }
            for &j in &group[a + 1..] {
                if kind[j] == Kind::Variable
                    && is_deferred(i) == is_deferred(j)
                    && closed_equal(&neighbours[i], i, &neighbours[j], j)
                {
                    kind[j] = Kind::Gone;
                    weight[i] += weight[j];
                    weight[j] = 0;
                    members[i].push(j);
                }
            }
        }
    }
    // Deferred variables: the count of their neighbours that the loop has still to eliminate, and for each
    // variable the deferred variables that wait for it.
    let mut pending = vec![0usize; n];
    let mut waiting: Vec<Vec<usize>> = vec![Vec::new(); if deferred.is_empty() { 0 } else { n }];
    let mut dense_row = vec![false; if deferred.is_empty() { 0 } else { n }];
    for &i in &last {
        if let Some(flag) = dense_row.get_mut(i) {
            *flag = true;
        }
    }
    for d in 0..n {
        if !is_deferred(d) || dense_row[d] {
            continue;
        }
        for &j in &neighbours[d] {
            if !is_deferred(j) && !dense_row[j] {
                pending[d] += 1;
                waiting[j].push(d);
            }
        }
    }
    let mut adjacent_variables: Vec<Vec<usize>> = neighbours;
    for list in &mut adjacent_variables {
        list.retain(|&j| kind[j] == Kind::Variable);
    }
    let mut adjacent_elements: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut element_variables: Vec<Vec<usize>> = vec![Vec::new(); n];
    let mut remaining: usize = weight.iter().sum();
    let mut degree = vec![0usize; n];
    let mut queue = BTreeSet::new();
    for i in 0..n {
        if kind[i] == Kind::Variable {
            degree[i] = adjacent_variables[i].iter().map(|&j| weight[j]).sum();
            if pending[i] == 0 {
                queue.insert((degree[i], i));
            }
        }
    }
    // Tags: `mark` for set membership in the newest element, `outside` for |Le \ Lp| of each element.
    let mut mark = vec![usize::MAX; n];
    let mut outside: Vec<Option<usize>> = vec![None; n];
    let mut step = 0usize;
    loop {
        let p = match queue.pop_first() {
            Some((_, p)) => p,
            None => {
                // Deferred variables whose neighbours are all deferred or dense: none is left to wait for.
                match (0..n).find(|&i| kind[i] == Kind::Variable) {
                    Some(i) => {
                        pending[i] = 0;
                        i
                    }
                    None => break,
                }
            }
        };
        step += 1;
        // The new element: every live variable reachable from p through a variable edge or an element.
        let absorbed = std::mem::take(&mut adjacent_elements[p]);
        let mut element = Vec::new();
        mark[p] = step;
        let mut gather = |j: usize, element: &mut Vec<usize>| {
            if kind[j] == Kind::Variable && mark[j] != step {
                mark[j] = step;
                element.push(j);
            }
        };
        for &j in &adjacent_variables[p] {
            gather(j, &mut element);
        }
        for &e in &absorbed {
            if kind[e] == Kind::Element {
                for &j in &element_variables[e] {
                    gather(j, &mut element);
                }
            }
        }
        for &e in &absorbed {
            if kind[e] == Kind::Element {
                kind[e] = Kind::Gone;
                element_variables[e] = Vec::new();
            }
        }
        adjacent_variables[p] = Vec::new();
        kind[p] = Kind::Element;
        remaining -= weight[p];
        sequence.push(p);
        if !waiting.is_empty() {
            for &v in std::iter::once(&p).chain(&members[p]) {
                for &d in &waiting[v] {
                    pending[d] -= 1;
                    if pending[d] == 0 && kind[d] == Kind::Variable && mark[d] != step {
                        queue.insert((degree[d], d));
                    }
                }
            }
        }
        sequence.append(&mut members[p]);
        let element_weight: usize = element.iter().map(|&j| weight[j]).sum();
        fill = fill.saturating_add(weight[p] * element_weight + weight[p] * (weight[p] - 1) / 2);
        // Prune the lists of the variables of the new element and count |Le \ Lp| for their other elements.
        let mut touched = Vec::new();
        for &i in &element {
            queue.remove(&(degree[i], i));
            let list = &mut adjacent_elements[i];
            list.retain(|&e| kind[e] == Kind::Element);
            for &e in list.iter() {
                let left = match outside[e] {
                    Some(left) => left,
                    None => {
                        let vars = &mut element_variables[e];
                        vars.retain(|&j| kind[j] == Kind::Variable);
                        touched.push(e);
                        vars.iter().map(|&j| weight[j]).sum()
                    }
                };
                outside[e] = Some(left.saturating_sub(weight[i]));
            }
            list.push(p);
            adjacent_variables[i].retain(|&j| kind[j] == Kind::Variable && mark[j] != step);
        }
        // Approximate external degrees; absorb elements that lie inside the new one.
        for &i in &element {
            let mut bound = adjacent_variables[i]
                .iter()
                .map(|&j| weight[j])
                .sum::<usize>();
            bound += element_weight - weight[i];
            let list = &mut adjacent_elements[i];
            list.retain(|&e| {
                if e == p {
                    return true;
                }
                let left = outside[e].unwrap_or(0);
                if left == 0 {
                    kind[e] = Kind::Gone;
                    false
                } else {
                    bound += left;
                    true
                }
            });
            let previous = degree[i] + element_weight - weight[i];
            degree[i] = bound.min(previous).min(remaining - weight[i]);
        }
        for e in touched {
            outside[e] = None;
        }
        // Merge indistinguishable variables of the new element.
        let hashes: Vec<u64> = element
            .iter()
            .map(|&i| {
                let elements = adjacent_elements[i]
                    .iter()
                    .filter(|&&e| kind[e] == Kind::Element);
                elements
                    .chain(&adjacent_variables[i])
                    .fold(0u64, |h, &j| h.wrapping_add(j as u64))
            })
            .collect();
        let mut buckets: HashMap<u64, Vec<usize>> = HashMap::new();
        for (&i, &hash) in element.iter().zip(&hashes) {
            buckets.entry(hash).or_default().push(i);
        }
        for (&i, hash) in element.iter().zip(hashes) {
            let bucket = buckets.get(&hash).map(Vec::as_slice).unwrap_or(&[]);
            if kind[i] != Kind::Variable || bucket.len() < 2 || bucket[0] != i {
                continue;
            }
            let bucket = bucket.to_vec();
            for (a, &x) in bucket.iter().enumerate() {
                if kind[x] != Kind::Variable {
                    continue;
                }
                for &y in &bucket[a + 1..] {
                    if kind[y] == Kind::Variable
                        && is_deferred(x) == is_deferred(y)
                        && same_set(&adjacent_variables[x], &adjacent_variables[y], |_| true)
                        && same_set(&adjacent_elements[x], &adjacent_elements[y], |e| {
                            kind[e] == Kind::Element
                        })
                    {
                        kind[y] = Kind::Gone;
                        weight[x] += weight[y];
                        degree[x] = degree[x].saturating_sub(weight[y]);
                        weight[y] = 0;
                        let moved = std::mem::take(&mut members[y]);
                        members[x].push(y);
                        members[x].extend(moved);
                        adjacent_variables[y] = Vec::new();
                        adjacent_elements[y] = Vec::new();
                    }
                }
            }
        }
        element.retain(|&j| kind[j] == Kind::Variable);
        for &i in &element {
            if pending[i] == 0 {
                queue.insert((degree[i], i));
            }
        }
        element_variables[p] = element;
    }
    fill = fill.saturating_add(last.len() * last.len().saturating_sub(1) / 2);
    sequence.extend(last);
    (sequence, fill)
}

/// Whether `a ∪ {i}` equals `b ∪ {j}` for sorted lists without self loops.
fn closed_equal(a: &[usize], i: usize, b: &[usize], j: usize) -> bool {
    if a.len() != b.len() {
        return false;
    }
    let mut x = a.iter().copied().chain([i]).collect::<Vec<_>>();
    let mut y = b.iter().copied().chain([j]).collect::<Vec<_>>();
    x.sort_unstable();
    y.sort_unstable();
    x == y
}

/// Whether the entries of `a` and `b` that pass `keep` form the same set.
fn same_set(a: &[usize], b: &[usize], keep: impl Fn(usize) -> bool) -> bool {
    let mut x: Vec<usize> = a.iter().copied().filter(|&v| keep(v)).collect();
    let mut y: Vec<usize> = b.iter().copied().filter(|&v| keep(v)).collect();
    if x.len() != y.len() {
        return false;
    }
    x.sort_unstable();
    y.sort_unstable();
    x == y
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The pattern of a grid of `nx × ny` nodes with `d` coordinates each and four-node elements.
    fn grid(nx: usize, ny: usize, d: usize) -> (usize, Vec<(usize, usize)>) {
        let mut entries = Vec::new();
        for i in 0..nx - 1 {
            for j in 0..ny - 1 {
                let ids = [
                    i * ny + j,
                    (i + 1) * ny + j,
                    (i + 1) * ny + j + 1,
                    i * ny + j + 1,
                ];
                for a in ids {
                    for b in ids {
                        for r in 0..d {
                            for c in 0..d {
                                entries.push((a * d + r, b * d + c));
                            }
                        }
                    }
                }
            }
        }
        (nx * ny * d, entries)
    }

    /// Entries of the Cholesky factor of the symmetric pattern eliminated in the order `position`.
    fn fill(n: usize, entries: &[(usize, usize)], position: &[usize]) -> usize {
        let mut rows: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); n];
        for &(i, j) in entries {
            let (a, b) = (position[i], position[j]);
            rows[a.min(b)].insert(a.max(b));
        }
        let mut total = 0;
        for k in 0..n {
            let row = std::mem::take(&mut rows[k]);
            total += row.len();
            let mut it = row.iter().copied().filter(|&j| j != k);
            if let Some(first) = it.next() {
                let rest: Vec<usize> = it.collect();
                rows[first].extend(rest);
            }
        }
        total
    }

    #[test]
    fn the_order_is_a_permutation_that_reduces_the_fill_of_a_grid() {
        let (n, entries) = grid(40, 40, 1);
        let position = minimum_degree_order(n, entries.iter().copied()).unwrap();
        let mut seen = vec![false; n];
        for &k in &position {
            assert!(!seen[k]);
            seen[k] = true;
        }
        let natural: Vec<usize> = (0..n).collect();
        let reduced = fill(n, &entries, &position);
        // The count of the order is the symbolic fill (the diagonal aside).
        let (_, counted) = order_and_fill(n, entries.iter().copied(), &[]).unwrap();
        assert_eq!(counted + n, reduced);
        let banded = fill(n, &entries, &natural);
        assert!(reduced * 5 < banded * 3, "{reduced} {banded}");
        // The order depends on the pattern only, not on the order of the entries.
        let mut reversed = entries.clone();
        reversed.reverse();
        assert_eq!(minimum_degree_order(n, reversed).unwrap(), position);
    }

    #[test]
    fn coordinates_of_one_node_stay_together_and_dense_rows_go_last() {
        // A star: node 0 couples to all others, which only couple to it.
        let n = 40;
        let entries: Vec<_> = (1..n).map(|j| (0, j)).collect();
        let position = minimum_degree_order(n, entries).unwrap();
        assert!(position[0] >= n - 2);
        // Three coordinates per node of a chain of nodes.
        let (n, entries) = grid(6, 2, 3);
        let position = minimum_degree_order(n, entries).unwrap();
        for node in 0..12 {
            let first = position[3 * node];
            for r in 1..3 {
                assert_eq!(position[3 * node + r].abs_diff(first), r);
            }
        }
    }

    #[test]
    fn identical_closed_neighbourhoods_are_equal() {
        // 0 and 1 couple to each other and to 2: {0, 1, 2} both.
        assert!(closed_equal(&[1, 2], 0, &[0, 2], 1));
        // 0 couples to 1 and 2, 1 only to 0: {0, 1, 2} and {0, 1}.
        assert!(!closed_equal(&[1, 2], 0, &[0], 1));
        // 0 and 1 share the neighbour 2 but do not couple: {0, 2} and {1, 2}.
        assert!(!closed_equal(&[2], 0, &[2], 1));
    }

    #[test]
    fn out_of_range_entries_are_rejected() {
        assert_eq!(
            minimum_degree_order(3, [(0, 3)]),
            Err(LinearError::InvalidEntry)
        );
        assert_eq!(minimum_degree_order(0, []), Ok(Vec::new()));
        assert_eq!(minimum_degree_order(2, []), Ok(vec![0, 1]));
    }

    #[test]
    fn deferred_variables_follow_their_neighbours() {
        // A chain 0-1-2-3 and the zero-diagonal rows 4 (coupled to 0 and 3) and 5 (coupled to 4 only).
        let entries = [(0, 1), (1, 2), (2, 3), (4, 0), (4, 3), (5, 4)];
        let deferred = [false, false, false, false, true, true];
        let (position, _) = order_and_fill(6, entries, &deferred).unwrap();
        assert!(position[4] > position[0] && position[4] > position[3]);
        // Row 5 waits for no one: its only neighbour is deferred too.
        let mut seen = position.clone();
        seen.sort_unstable();
        assert_eq!(seen, [0, 1, 2, 3, 4, 5]);
        // Without deferral the low degree of row 5 takes it first.
        assert_eq!(minimum_degree_order(6, entries).unwrap()[5], 0);
        assert_eq!(
            order_and_fill(6, entries, &deferred[..5]),
            Err(LinearError::InvalidInput)
        );
    }
}
