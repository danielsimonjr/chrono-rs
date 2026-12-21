//! Checked component views for ChVector2, ChVector3 and ChQuaternion.
//! A view borrows the supplied components directly, independent of struct layout.
use super::{Quat, Vec2, Vec3};
use core::marker::PhantomData;

/// A typed mutable window of an existing vector of scalars. Use
/// [Vec2::map], [Vec3::map] or [Quat::map] to borrow the window.
#[derive(Debug)]
pub struct Mapped<'a, T, const N: usize> {
    values: &'a mut [f64; N],
    ty: PhantomData<T>,
}

impl<T, const N: usize> Mapped<'_, T, N>
where
    T: From<[f64; N]> + Into<[f64; N]>,
{
    /// Access the live components, in WXYZ order for quaternions.
    pub fn data(&self) -> &[f64; N] {
        self.values
    }

    pub fn data_mut(&mut self) -> &mut [f64; N] {
        self.values
    }

    /// Take an independent snapshot of the current value.
    pub fn get(&self) -> T {
        (*self.values).into()
    }

    /// Assign an evaluated expression to this window.
    pub fn set(&mut self, value: T) {
        *self.values = value.into();
    }
}

macro_rules! components {
    ($ty:ty, $n:literal, $($field:ident),+) => {
        impl From<[f64; $n]> for $ty {
            fn from([$($field),+]: [f64; $n]) -> Self {
                Self { $($field),+ }
            }
        }
        impl From<$ty> for [f64; $n] {
            fn from(value: $ty) -> Self {
                [$(value.$field),+]
            }
        }
        impl $ty {
            /// Borrow the components starting at a scalar offset, or return
            /// `None` when the complete value would not fit.
            pub fn map(storage: &mut [f64], offset: usize) -> Option<Mapped<'_, Self, $n>> {
                let values = storage.get_mut(offset..)?.get_mut(..$n)?.try_into().ok()?;
                Some(Mapped { values, ty: PhantomData })
            }
        }
    };
}

components!(Vec2, 2, x, y);
components!(Vec3, 3, x, y, z);
components!(Quat, 4, w, x, y, z);
