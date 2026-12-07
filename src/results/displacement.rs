use nalgebra::SVector;
use std::ops::{Deref, DerefMut, Mul};
#[derive(Debug, Clone, Copy)]
pub struct Displacement<const D: usize>(pub SVector<f64, D>);

impl<const D: usize> Deref for Displacement<D> {
    type Target = SVector<f64, D>;
    fn deref(&self) -> &SVector<f64, D> {
        &self.0
    }
}

impl<const D: usize> Mul<f64> for Displacement<D> {
    type Output = Displacement<D>;
    fn mul(self, rhs: f64) -> Self::Output {
        Displacement(self.0 * rhs)
    }
}

impl<const D: usize> Mul<Displacement<D>> for f64 {
    type Output = Displacement<D>;
    fn mul(self, rhs: Displacement<D>) -> Self::Output {
        Displacement(rhs.0 * self)
    }
}

impl<const D: usize> DerefMut for Displacement<D> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}
