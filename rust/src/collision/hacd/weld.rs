//! `dgVertexListToIndexList` (dgTypes.cpp): weld points with a tolerance.
//! The order of the result decides the order of the hulls.

/// Rows above which the list is first split in two.
const SPLIT: usize = 3 * 1024 * 32;

#[derive(Clone, Copy)]
struct Row {
    /// Place in the result, or none yet.
    index: Option<u32>,
    source: u32,
    value: [f64; 4],
}

/// Weld equal rows: three coordinates and the layer, each within `tolerance`
/// times the shortest side of the bounding box. Returns the rows that stay
/// and the index of every input row in them.
pub(super) fn weld(input: &[[f64; 4]], tolerance: f64) -> (Vec<[f64; 4]>, Vec<u32>) {
    let mut rows: Vec<Row> = input
        .iter()
        .enumerate()
        .map(|(i, &value)| Row {
            index: None,
            source: i as u32,
            value,
        })
        .collect();
    let count = split(&mut rows, tolerance);
    let mut map = vec![0; rows.len()];
    for r in &rows {
        map[r.source as usize] = r.index.unwrap_or(0);
    }
    (rows[..count].iter().map(|r| r.value).collect(), map)
}

/// The count, sums and scaled variances of the coordinates.
fn variance(rows: &[Row]) -> ([f64; 3], [f64; 3]) {
    let (mut sum, mut squares) = ([0.; 3], [0.; 3]);
    for r in rows {
        for i in 0..3 {
            sum[i] += r.value[i];
            squares[i] += r.value[i] * r.value[i];
        }
    }
    let n = rows.len() as f64;
    (
        sum,
        std::array::from_fn(|i| n * squares[i] - sum[i] * sum[i]),
    )
}

/// `QuickSortVertices`.
fn split(rows: &mut [Row], tolerance: f64) -> usize {
    if rows.len() <= SPLIT {
        return sort(rows, tolerance);
    }
    let (sum, [x, y, z]) = variance(rows);
    let mut axis = 0;
    if y > x && y > z {
        axis = 1;
    }
    if z > x && z > y {
        axis = 2;
    }
    let middle = sum[axis] / rows.len() as f64;
    let (mut i, mut j) = (0, rows.len() as isize - 1);
    loop {
        while rows[i as usize].value[axis] < middle {
            i += 1;
        }
        while rows[j as usize].value[axis] > middle {
            j -= 1;
        }
        if i <= j {
            rows.swap(i as usize, j as usize);
            i += 1;
            j -= 1;
        }
        if i > j {
            break;
        }
    }
    let at = i as usize;
    if at == 0 || at >= rows.len() {
        // All rows on one side: C++ would repeat this without end.
        return sort(rows, tolerance);
    }
    let (left, right) = rows.split_at_mut(at);
    let (first, second) = (split(left, tolerance), split(right, tolerance));
    for i in 0..second {
        rows[first + i].value = rows[at + i].value;
    }
    for r in &mut rows[at..] {
        r.index = r.index.map(|i| i + first as u32);
    }
    first + second
}

/// `SortVertices`.
fn sort(rows: &mut [Row], tolerance: f64) -> usize {
    let (mut lower, mut upper) = ([1e10; 3], [-1e10; 3]);
    for r in rows.iter() {
        for i in 0..3 {
            if r.value[i] < lower[i] {
                lower[i] = r.value[i];
            }
            if r.value[i] > upper[i] {
                upper[i] = r.value[i];
            }
        }
    }
    let shortest = (0..3).fold(f64::INFINITY, |m, i| f64::min(m, upper[i] - lower[i]));
    let tolerance = tolerance * shortest.max(1e-3) + f64::from(1e-12_f32);
    let window = 2. * tolerance + 1e-4;
    let (_, [x, y, z]) = variance(rows);
    let axis = if y >= x && y >= z {
        1
    } else if z >= x && z >= y {
        2
    } else {
        0
    };
    quick_sort(rows, axis);
    let mut count = 0;
    for i in 0..rows.len() {
        if rows[i].index.is_some() {
            continue;
        }
        let value = rows[i].value;
        let end = value[axis] + window;
        for r in &mut rows[i + 1..] {
            if r.index.is_some() {
                continue;
            }
            if r.value[axis] >= end {
                break;
            }
            if (0..4).all(|t| (value[t] - r.value[t]).abs() <= tolerance) {
                r.index = Some(count as u32);
            }
        }
        rows[count].value = value;
        rows[i].index = Some(count as u32);
        count += 1;
    }
    count
}

/// Quicksort down to nine rows, then insertion; not stable.
fn quick_sort(rows: &mut [Row], axis: usize) {
    let mut stack = vec![(0, rows.len() as isize - 1)];
    while let Some((low, high)) = stack.pop() {
        if high - low > 8 {
            let (mut i, mut j) = (low, high);
            let pivot = rows[((low + high) >> 1) as usize].value[axis];
            while i <= j {
                while rows[i as usize].value[axis] < pivot {
                    i += 1;
                }
                while rows[j as usize].value[axis] > pivot {
                    j -= 1;
                }
                if i <= j {
                    rows.swap(i as usize, j as usize);
                    i += 1;
                    j -= 1;
                }
            }
            if i < high {
                stack.push((i, high));
            }
            if low < j {
                stack.push((low, j));
            }
        } else {
            for i in low + 1..=high {
                let mut j = i as usize;
                while j > 0 && rows[j - 1].value[axis] > rows[j].value[axis] {
                    rows.swap(j - 1, j);
                    j -= 1;
                }
            }
        }
    }
}
