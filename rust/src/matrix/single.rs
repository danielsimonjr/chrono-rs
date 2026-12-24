//! ChMatrix66f and 6 by 6 blocks of dynamic float matrices.
use super::StorageOrder;
use core::{array::from_fn, ops::Mul};

/// Fixed row-major matrix for a 6-component vector, with f32 arithmetic.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Mat6f(pub [[f32; 6]; 6]);

#[derive(Clone, Copy)]
struct Block {
    start: usize,
    row_step: usize,
    col_step: usize,
}

impl Block {
    fn new(
        len: usize,
        [rows, cols]: [usize; 2],
        [r, c]: [usize; 2],
        order: StorageOrder,
    ) -> Option<Self> {
        if rows.checked_mul(cols)? != len || r.checked_add(6)? > rows || c.checked_add(6)? > cols {
            return None;
        }
        let (row_step, col_step) = match order {
            StorageOrder::RowMajor => (cols, 1),
            StorageOrder::ColumnMajor => (1, rows),
        };
        Some(Self {
            start: r * row_step + c * col_step,
            row_step,
            col_step,
        })
    }

    fn at(self, r: usize, c: usize) -> usize {
        self.start + r * self.row_step + c * self.col_step
    }
}

impl Mat6f {
    /// Copy the block starting at a zero-based [row, column] into row-major storage.
    pub fn read_block(
        data: &[f32],
        shape: [usize; 2],
        origin: [usize; 2],
        order: StorageOrder,
    ) -> Option<Self> {
        let block = Block::new(data.len(), shape, origin, order)?;
        Some(Self(from_fn(|r| from_fn(|c| data[block.at(r, c)]))))
    }

    /// Overwrite just this block. Shape or bounds errors leave the destination unchanged.
    pub fn write_block(
        self,
        data: &mut [f32],
        shape: [usize; 2],
        origin: [usize; 2],
        order: StorageOrder,
    ) -> Option<()> {
        let block = Block::new(data.len(), shape, origin, order)?;
        for (r, row) in self.0.into_iter().enumerate() {
            for (c, value) in row.into_iter().enumerate() {
                data[block.at(r, c)] = value;
            }
        }
        Some(())
    }

    pub fn transpose(self) -> Self {
        Self(from_fn(|r| from_fn(|c| self.0[c][r])))
    }
}

fn dot(a: [f32; 6], b: [f32; 6]) -> f32 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

impl Mul<[f32; 6]> for Mat6f {
    type Output = [f32; 6];
    fn mul(self, rhs: [f32; 6]) -> Self::Output {
        self.0.map(|row| dot(row, rhs))
    }
}

impl Mul for Mat6f {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        let columns = rhs.transpose().0;
        Self(self.0.map(|row| columns.map(|column| dot(row, column))))
    }
}
