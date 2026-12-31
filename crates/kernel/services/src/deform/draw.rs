//! Display meshes moved by a deform's map at a drag's pace (scx-deform `space::draw`).

pub use scx_deform::space::draw::{Cut, Drawn, Moved, Shape};
use scx_num::vector3d::{Point3, Vec3 as Scx};
use solidcraft_values::{Mesh, Vec3};

/// `mesh` with its visible edges, as the drawing reads it.
#[must_use]
pub fn shape(mesh: &Mesh) -> Shape<'_, Vec3> {
    let Mesh { positions, normals, triangles, edges, .. } = mesh;
    let shown = |(i, _): &(usize, &Vec<Vec3>)| mesh.shaded_edge_visible(*i);
    Shape { points: positions, normals, triangles, lines: edges.iter().enumerate().filter(shown).map(|(_, e)| e.as_slice()).collect() }
}

/// A drawn place as the app's vector.
#[must_use]
pub fn place(p: Point3) -> Vec3 {
    Vec3::new(p.x, p.y, p.z)
}

/// A drawn direction as the app's vector.
#[must_use]
pub fn way(v: Scx) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}
