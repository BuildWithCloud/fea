use crate::model::force::Force;

#[derive(Debug)]
pub struct Reaction<const D: usize> {
    #[allow(dead_code)]
    pub node_id: usize,
    #[allow(dead_code)]
    pub force: Force<D>,
}
