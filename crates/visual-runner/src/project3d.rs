//! Pure-Rust 2D detection -> 3D `base_link` projection fusing `x2-media-server` E1R 3D LiDAR cloud,
//! camera intrinsics, and Lingxi X2 head forward kinematics (`head_q: [yaw, pitch]`).
use edge_core::x2_nav::{
    BaseLinkPose3D, VisualProjectRequest, VisualProjectResponse, VisualProjectedObject,
};
use serde_json::Value;
use std::{
    io::{Read, Write},
    net::TcpStream,
    time::{Duration, Instant},
};

#[derive(Clone, Copy, Debug)]
pub struct CameraIntrinsics {
    pub width: f64,
    pub height: f64,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
}

impl CameraIntrinsics {
    pub fn nominal_for_camera(camera_id: &str, width: u32, height: u32) -> Self {
        let w = width.max(1) as f64;
        let h = height.max(1) as f64;
        let hfov_deg: f64 = match camera_id {
            "rgbd_rgb" => 86.0,
            "stereo_left" | "stereo_right" => 78.0,
            _ => 80.0, // front_center nominal horizontal FoV
        };
        let fx = w / (2.0 * (hfov_deg.to_radians() / 2.0).tan());
        Self {
            width: w,
            height: h,
            fx,
            fy: fx,
            cx: (w - 1.0) * 0.5,
            cy: (h - 1.0) * 0.5,
        }
    }
}

/// Simple synchronous HTTP GET for loopback `x2-media-server` JSON endpoints.
fn loopback_http_get_json(base_url: &str, path: &str) -> Result<Value, String> {
    let stripped = base_url
        .trim_start_matches("http://")
        .trim_end_matches('/');
    let mut stream = TcpStream::connect(stripped).map_err(|e| format!("media_connect: {e}"))?;
    let _ = stream.set_read_timeout(Some(Duration::from_millis(800)));
    let _ = stream.set_write_timeout(Some(Duration::from_millis(400)));
    let req = format!(
        "GET {path} HTTP/1.1\r\nHost: {stripped}\r\nConnection: close\r\n\r\n"
    );
    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("media_write: {e}"))?;
    let mut buf = Vec::with_capacity(65536);
    stream
        .read_to_end(&mut buf)
        .map_err(|e| format!("media_read: {e}"))?;
    let Some(split) = buf.windows(4).position(|w| w == b"\r\n\r\n") else {
        return Err("media_http_malformed".into());
    };
    let head = String::from_utf8_lossy(&buf[..split]);
    if !head.starts_with("HTTP/1.1 200") && !head.starts_with("HTTP/1.0 200") {
        return Err(format!(
            "media_http_status:{}",
            head.lines().next().unwrap_or("")
        ));
    }
    serde_json::from_slice(&buf[split + 4..]).map_err(|e| format!("media_json: {e}"))
}

fn fetch_camera_intrinsics(
    media_url: &str,
    camera_id: &str,
    req_w: Option<u32>,
    req_h: Option<u32>,
) -> CameraIntrinsics {
    let fallback_w = req_w.unwrap_or(640);
    let fallback_h = req_h.unwrap_or(480);
    if camera_id == "rgbd_rgb" {
        if let Ok(v) = loopback_http_get_json(media_url, "/v1/x2/vision/rgbd_depth/info") {
            if let (Some(w), Some(h), Some(fx), Some(fy), Some(cx), Some(cy)) = (
                v["width"].as_f64(),
                v["height"].as_f64(),
                v["fx"].as_f64(),
                v["fy"].as_f64(),
                v["cx"].as_f64(),
                v["cy"].as_f64(),
            ) {
                if w > 0.0 && h > 0.0 && fx > 1.0 && fy > 1.0 {
                    return CameraIntrinsics {
                        width: w,
                        height: h,
                        fx,
                        fy,
                        cx,
                        cy,
                    };
                }
            }
        }
    } else if let Ok(v) = loopback_http_get_json(media_url, "/v1/x2/vision/head_cameras/info") {
        if let Some(cam) = v["cameras"].get(camera_id) {
            if let (Some(w), Some(h), Some(fx), Some(fy), Some(cx), Some(cy)) = (
                cam["width"].as_f64(),
                cam["height"].as_f64(),
                cam["fx"].as_f64(),
                cam["fy"].as_f64(),
                cam["cx"].as_f64(),
                cam["cy"].as_f64(),
            ) {
                if w > 0.0 && h > 0.0 && fx > 1.0 && fy > 1.0 {
                    return CameraIntrinsics {
                        width: w,
                        height: h,
                        fx,
                        fy,
                        cx,
                        cy,
                    };
                }
            }
        }
    }
    CameraIntrinsics::nominal_for_camera(camera_id, fallback_w, fallback_h)
}

fn fetch_lidar_cloud_base_link(media_url: &str) -> Vec<[f64; 3]> {
    // Chest LiDAR nominal mounting offset in base_link (Lingxi X2 URDF: front chest ~x=0.11m, z=0.92m)
    const LIDAR_OFFSET: [f64; 3] = [0.11, 0.0, 0.92];
    let Ok(v) = loopback_http_get_json(media_url, "/v1/x2/lidar/dense_3d?frames=4&voxel_mm=20")
    else {
        return Vec::new();
    };
    let Some(arr) = v["points_mm"].as_array() else {
        return Vec::new();
    };
    let mut pts = Vec::with_capacity(arr.len() / 3);
    for chunk in arr.chunks_exact(3) {
        if let (Some(x), Some(y), Some(z)) = (chunk[0].as_f64(), chunk[1].as_f64(), chunk[2].as_f64()) {
            pts.push([
                x * 0.001 + LIDAR_OFFSET[0],
                y * 0.001 + LIDAR_OFFSET[1],
                z * 0.001 + LIDAR_OFFSET[2],
            ]);
        }
    }
    pts
}

/// Transform a point from `base_link` into head camera optical frame (`+X right, +Y down, +Z forward`).
/// Lingxi X2 nominal head camera origin in `base_link`: `[0.04, 0.0, 1.32]`, rotated by `head_q = [yaw, pitch]`.
pub fn base_link_to_cam_optical(p_base: [f64; 3], head_q: [f64; 2]) -> [f64; 3] {
    let cam_origin = [0.04, 0.0, 1.32];
    let dx = p_base[0] - cam_origin[0];
    let dy = p_base[1] - cam_origin[1];
    let dz = p_base[2] - cam_origin[2];

    let (sy, cy) = head_q[0].sin_cos();
    let (sp, cp) = head_q[1].sin_cos();
    // Inverse yaw (Rz(-yaw))
    let x1 = cy * dx + sy * dy;
    let y1 = -sy * dx + cy * dy;
    let z1 = dz;
    // Inverse pitch (Ry(-pitch)): positive pitch looks downward in standard robotics head URDF
    let xf = cp * x1 - sp * z1;
    let yf = y1;
    let zf = sp * x1 + cp * z1;

    // Robot forward/left/up (+X,+Y,+Z) -> optical right/down/forward (+X=-Y, +Y=-Z, +Z=+X)
    [-yf, -zf, xf]
}

/// Inverse transform: camera optical frame (`+X right, +Y down, +Z forward`) -> `base_link` (`+X fwd, +Y left, +Z up`).
pub fn cam_optical_to_base_link(p_opt: [f64; 3], head_q: [f64; 2]) -> [f64; 3] {
    let cam_origin = [0.04, 0.0, 1.32];
    let xf = p_opt[2];
    let yf = -p_opt[0];
    let zf = -p_opt[1];

    let (sy, cy) = head_q[0].sin_cos();
    let (sp, cp) = head_q[1].sin_cos();
    // Ry(+pitch)
    let x1 = cp * xf + sp * zf;
    let y1 = yf;
    let z1 = -sp * xf + cp * zf;
    // Rz(+yaw)
    let dx = cy * x1 - sy * y1;
    let dy = sy * x1 + cy * y1;
    let dz = z1;

    [cam_origin[0] + dx, cam_origin[1] + dy, cam_origin[2] + dz]
}

pub fn project_detections_with_cloud(
    req: &VisualProjectRequest,
    intr: CameraIntrinsics,
    lidar_base_pts: &[[f64; 3]],
) -> Vec<VisualProjectedObject> {
    // Pre-project LiDAR points into image pixels (u, v, depth_z)
    let mut proj_pts: Vec<(f64, f64, f64)> = Vec::with_capacity(lidar_base_pts.len());
    for &pb in lidar_base_pts {
        let po = base_link_to_cam_optical(pb, req.head_q);
        if po[2] < 0.25 || po[2] > 6.5 {
            continue;
        }
        let u = intr.fx * (po[0] / po[2]) + intr.cx;
        let v = intr.fy * (po[1] / po[2]) + intr.cy;
        if u >= 0.0 && u < intr.width && v >= 0.0 && v < intr.height {
            proj_pts.push((u, v, po[2]));
        }
    }

    let mut out = Vec::with_capacity(req.detections.len());
    for det in &req.detections {
        let [x1_raw, y1_raw, x2_raw, y2_raw] = det.bbox_xyxy;
        let (x1, y1, x2, y2) = if det.normalized {
            (
                x1_raw * intr.width / 1000.0,
                y1_raw * intr.height / 1000.0,
                x2_raw * intr.width / 1000.0,
                y2_raw * intr.height / 1000.0,
            )
        } else {
            (x1_raw, y1_raw, x2_raw, y2_raw)
        };
        let (x1, x2) = (x1.min(x2).clamp(0.0, intr.width), x1.max(x2).clamp(0.0, intr.width));
        let (y1, y2) = (y1.min(y2).clamp(0.0, intr.height), y1.max(y2).clamp(0.0, intr.height));
        let bw = (x2 - x1).max(2.0);
        let bh = (y2 - y1).max(2.0);
        let uc = (x1 + x2) * 0.5;
        let vc = (y1 + y2) * 0.5;

        // Inner 60% bbox crop to avoid background edge bleed when sampling LiDAR ray-cone
        let ix1 = x1 + bw * 0.20;
        let ix2 = x2 - bw * 0.20;
        let iy1 = y1 + bh * 0.20;
        let iy2 = y2 - bh * 0.20;

        let mut depths: Vec<f64> = proj_pts
            .iter()
            .filter(|&&(u, v, _)| u >= ix1 && u <= ix2 && v >= iy1 && v <= iy2)
            .map(|&(_, _, z)| z)
            .collect();

        let (depth_m, source, conf_mul) = if !depths.is_empty() {
            depths.sort_by(|a, b| a.total_cmp(b));
            // 25th percentile robustly picks foreground object surface over wall behind it
            let idx = (depths.len() / 4).min(depths.len() - 1);
            (depths[idx], "lidar_ray_cone".to_string(), 1.0)
        } else {
            // Geometric fallback: intersect bottom of bbox with floor plane (z = 0.05m) if looking downward,
            // otherwise estimate nominal indoor object distance 1.6m clamped to [0.5, 4.5].
            let ray_opt = [(uc - intr.cx) / intr.fx, (y2 - intr.cy) / intr.fy, 1.0];
            let p0 = cam_optical_to_base_link([0.0, 0.0, 0.0], req.head_q);
            let p1 = cam_optical_to_base_link(ray_opt, req.head_q);
            let dz = p1[2] - p0[2];
            let est_d = if dz < -0.08 {
                ((0.05 - p0[2]) / dz).clamp(0.5, 4.5)
            } else {
                1.6
            };
            (est_d, "pinhole_fallback".to_string(), 0.65)
        };

        let x_opt = (uc - intr.cx) * depth_m / intr.fx;
        let y_opt = (vc - intr.cy) * depth_m / intr.fy;
        let base_xyz = cam_optical_to_base_link([x_opt, y_opt, depth_m], req.head_q);
        let size_w = (bw * depth_m / intr.fx).clamp(0.08, 2.5);
        let size_h = (bh * depth_m / intr.fy).clamp(0.08, 2.5);
        let size_d = (size_w * 0.6).clamp(0.08, 1.5);

        out.push(VisualProjectedObject {
            detection: det.clone(),
            base_pose: BaseLinkPose3D {
                x_m: (base_xyz[0] * 1000.0).round() / 1000.0,
                y_m: (base_xyz[1] * 1000.0).round() / 1000.0,
                z_m: (base_xyz[2] * 1000.0).round() / 1000.0,
                size_x_m: (size_d * 1000.0).round() / 1000.0,
                size_y_m: (size_w * 1000.0).round() / 1000.0,
                size_z_m: (size_h * 1000.0).round() / 1000.0,
                yaw_rad: 0.0,
            },
            depth_m: (depth_m * 1000.0).round() / 1000.0,
            source,
            confidence: (det.score * conf_mul).clamp(0.0, 1.0),
        });
    }
    out
}

pub fn handle_project_request(media_url: &str, req: &VisualProjectRequest) -> VisualProjectResponse {
    let t0 = Instant::now();
    let intr = fetch_camera_intrinsics(media_url, &req.camera_id, req.image_width, req.image_height);
    let cloud = fetch_lidar_cloud_base_link(media_url);
    let objects = project_detections_with_cloud(req, intr, &cloud);
    VisualProjectResponse {
        ok: true,
        infer_ms: (t0.elapsed().as_secs_f64() * 10000.0).round() / 10.0,
        objects,
        error: None,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::x2_nav::Detection2D;
    use serde_json::json;

    #[test]
    fn head_fk_roundtrip_and_lidar_ray_cone_projection() {
        let head_q = [0.25, 0.15];
        let pt_base = [1.8, 0.4, 0.85];
        let opt = base_link_to_cam_optical(pt_base, head_q);
        let back = cam_optical_to_base_link(opt, head_q);
        for i in 0..3 {
            assert!((back[i] - pt_base[i]).abs() < 1e-6);
        }

        let intr = CameraIntrinsics::nominal_for_camera("front_center", 640, 480);
        let req = VisualProjectRequest {
            request_id: "p1".into(),
            camera_id: "front_center".into(),
            head_q: [0.0, 0.0],
            detections: vec![Detection2D {
                label: "chair".into(),
                category: "furniture".into(),
                bbox_xyxy: [400.0, 400.0, 600.0, 600.0],
                normalized: true,
                score: 0.9,
                attributes: json!({}),
            }],
            image_width: Some(640),
            image_height: Some(480),
        };
        let cloud = vec![[1.54, 0.0, 1.32], [1.56, 0.02, 1.31], [3.5, 0.0, 1.32]];
        let objs = project_detections_with_cloud(&req, intr, &cloud);
        assert_eq!(objs.len(), 1);
        assert_eq!(objs[0].source, "lidar_ray_cone");
        assert!((objs[0].depth_m - 1.5).abs() < 0.05);
        assert!((objs[0].base_pose.x_m - 1.54).abs() < 0.05);
    }
}
