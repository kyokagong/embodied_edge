use super::{hardware::Hardware, types::Sensors};
pub type Rotation = [[f32; 3]; 3];
pub fn transpose(r: Rotation) -> Rotation {
    std::array::from_fn(|i| std::array::from_fn(|j| r[j][i]))
}
pub fn multiply(a: Rotation, b: Rotation) -> Rotation {
    std::array::from_fn(|i| std::array::from_fn(|j| (0..3).map(|k| a[i][k] * b[k][j]).sum()))
}
pub fn rotation(q: [f32; 4]) -> Result<Rotation, String> {
    let n = q.iter().map(|x| x * x).sum::<f32>();
    if !n.is_finite() || (n - 1.).abs() > 0.01 {
        return Err("Invalid IMU quaternion norm".into());
    }
    let [x, y, z, w] = q.map(|v| v / n.sqrt());
    Ok([
        [
            1. - 2. * (y * y + z * z),
            2. * (x * y - z * w),
            2. * (x * z + y * w),
        ],
        [
            2. * (x * y + z * w),
            1. - 2. * (x * x + z * z),
            2. * (y * z - x * w),
        ],
        [
            2. * (x * z - y * w),
            2. * (y * z + x * w),
            1. - 2. * (x * x + y * y),
        ],
    ])
}
pub fn yaw(r: Rotation) -> Rotation {
    let (x, y) = if r[0][0] * r[0][0] + r[1][0] * r[1][0] > 1e-8 {
        (r[0][0], r[1][0])
    } else {
        (r[1][1], -r[0][1])
    };
    let n = (x * x + y * y).sqrt().max(1e-8);
    [[x / n, -y / n, 0.], [y / n, x / n, 0.], [0., 0., 1.]]
}
pub fn pelvis(s: &Sensors, h: &Hardware) -> Result<Rotation, String> {
    Ok(multiply(
        rotation(s.quaternion_xyzw)?,
        transpose(h.imu_to_pelvis),
    ))
}
