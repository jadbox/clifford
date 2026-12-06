//! Shared mesh transforms for the 3D demos.
//!
//! One operation, many demos: a unit-X cylinder of `radius` is scaled to the
//! segment length, rotated onto the segment direction, and translated to its
//! start.

use three_d::*;

/// The transform that maps a unit-X cylinder of `radius` onto `p1 -> p2`.
///
/// A zero-length segment is the identity, never a NaN from `dir / 0`.
pub(crate) fn line_transform(p1: Vec3, p2: Vec3, radius: f32) -> Mat4 {
    let dir = p2 - p1;
    let length = dir.magnitude();
    if length < 1e-6 {
        return Mat4::identity();
    }
    let dir_normalized = dir / length;

    // Scale: length in X (cylinder along X), radius in Y/Z.
    let scale = Mat4::from_nonuniform_scale(length, radius, radius);

    // Rotate from the X axis to the target direction.
    let x_axis = vec3(1.0, 0.0, 0.0);
    let dot = x_axis.dot(dir_normalized);

    let rotation = if dot > 0.9999 {
        Mat4::identity()
    } else if dot < -0.9999 {
        Mat4::from_angle_y(Rad(std::f32::consts::PI))
    } else {
        let rot_axis = x_axis.cross(dir_normalized);
        let rot_axis_len = rot_axis.magnitude();
        if rot_axis_len < 1e-6 {
            Mat4::identity()
        } else {
            let rot_axis_normalized = rot_axis / rot_axis_len;
            let angle = dot.clamp(-1.0, 1.0).acos();
            Mat4::from_axis_angle(rot_axis_normalized, Rad(angle))
        }
    };

    // Translate to the start point (the cylinder runs 0..length along X).
    Mat4::from_translation(p1) * rotation * scale
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: Mat4, b: Mat4) -> bool {
        let cols = |m: Mat4| [m.x, m.y, m.z, m.w];
        let (a, b) = (cols(a), cols(b));
        a.iter().zip(b.iter()).all(|(ca, cb)| {
            (ca.x - cb.x).abs() < 1e-5
                && (ca.y - cb.y).abs() < 1e-5
                && (ca.z - cb.z).abs() < 1e-5
                && (ca.w - cb.w).abs() < 1e-5
        })
    }

    /// A zero segment is the identity, a +X segment is a pure scale, a
    /// translated +X segment translates after scaling, and +Y rotates the
    /// X cylinder onto +Y.
    #[test]
    fn line_transform_is_one_cylinder_law() {
        let r = 0.1;
        assert_eq!(
            line_transform(vec3(1.0, 2.0, 3.0), vec3(1.0, 2.0, 3.0), r),
            Mat4::identity()
        );
        assert_eq!(
            line_transform(vec3(0.0, 0.0, 0.0), vec3(1.0, 0.0, 0.0), r),
            Mat4::from_nonuniform_scale(1.0, r, r)
        );
        assert_eq!(
            line_transform(vec3(5.0, 0.0, 0.0), vec3(6.0, 0.0, 0.0), r),
            Mat4::from_translation(vec3(5.0, 0.0, 0.0))
                * Mat4::from_nonuniform_scale(1.0, r, r)
        );
        assert!(close(
            line_transform(vec3(0.0, 0.0, 0.0), vec3(0.0, 1.0, 0.0), r),
            Mat4::from_axis_angle(vec3(0.0, 0.0, 1.0), Rad(std::f32::consts::FRAC_PI_2))
                * Mat4::from_nonuniform_scale(1.0, r, r)
        ));
    }
}
