use nalgebra::SVector;
use std::ops::{Deref, DerefMut};
#[derive(Debug)]
pub struct Displacement<const D: usize>(pub SVector<f64, D>);

impl<const D: usize> Deref for Displacement<D> {
    type Target = SVector<f64, D>;
    fn deref(&self) -> &SVector<f64, D> {
        return &self.0;
    }
}

impl<const D: usize> DerefMut for Displacement<D> {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}
