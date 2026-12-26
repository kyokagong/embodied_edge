//! 3D semantic object fusion, cross-view deduplication, post-`stop_mapping` global TUM
//! loop-closure reprojection, and free-space `approach_pose` computation.
use crate::map_store::{interpolate_tum_pose, OccupancyPng, TumPoseSample};
use edge_core::x2_nav::{
    BaseLinkPose3D, GridMapTransform, MapWorldPose, SemanticObjectObservation,
    SemanticObjectRecord, VisualProjectedObject,
};
use serde_json::Value;

pub const DEDUP_MERGE_RADIUS_M: f64 = 0.65;
pub const APPROACH_STANDOFF_M: f64 = 0.75;

/// Transform an object pose from robot `base_link` into `map` coordinates given robot `map` pose.
pub fn base_to_map(robot_map: MapWorldPose, base_obj: BaseLinkPose3D) -> MapWorldPose {
    let (sy, cy) = robot_map.yaw_rad.sin_cos();
    let mx = robot_map.x_m + cy * base_obj.x_m - sy * base_obj.y_m;
    let my = robot_map.y_m + sy * base_obj.x_m + cy * base_obj.y_m;
    let mz = robot_map.z_m + base_obj.z_m;
    MapWorldPose {
        x_m: (mx * 1000.0).round() / 1000.0,
        y_m: (my * 1000.0).round() / 1000.0,
        z_m: (mz * 1000.0).round() / 1000.0,
        yaw_rad: robot_map.yaw_rad + base_obj.yaw_rad,
    }
}

#[derive(Clone, Debug)]
pub struct StagedSemanticObject {
    pub object_id: String,
    pub label: String,
    pub category: String,
    pub attributes: Value,
    pub pos_map: MapWorldPose,
    pub size_m: [f64; 3],
    pub confidence: f64,
    pub observations: Vec<SemanticObjectObservation>,
    pub best_crop_bytes: Option<Vec<u8>>,
    pub updated_at_ms: u64,
}

#[derive(Default, Debug)]
pub struct SemanticMapper {
    pub objects: Vec<StagedSemanticObject>,
    next_seq: u64,
}

impl SemanticMapper {
    pub fn clear(&mut self) {
        self.objects.clear();
        self.next_seq = 0;
    }

    pub fn ingest_projected(
        &mut self,
        stamp_sec: f64,
        camera_id: &str,
        robot_pose: MapWorldPose,
        projected: &[VisualProjectedObject],
        frame_jpeg: Option<&[u8]>,
        now_ms: u64,
    ) {
        for proj in projected {
            if proj.confidence < 0.35 {
                continue;
            }
            let world = base_to_map(robot_pose, proj.base_pose);
            let obs = SemanticObjectObservation {
                stamp_sec,
                camera_id: camera_id.to_string(),
                base_pose: proj.base_pose,
                score: proj.confidence,
                crop_path: None,
            };
            let label_norm = proj.detection.label.trim().to_ascii_lowercase();
            // Deduplicate / fuse with existing object of matching label within 0.65 m
            if let Some(existing) = self.objects.iter_mut().find(|o| {
                let dx = o.pos_map.x_m - world.x_m;
                let dy = o.pos_map.y_m - world.y_m;
                let dist = (dx * dx + dy * dy).sqrt();
                o.label.to_ascii_lowercase() == label_norm && dist <= DEDUP_MERGE_RADIUS_M
            }) {
                let n = existing.observations.len() as f64;
                existing.pos_map.x_m = ((existing.pos_map.x_m * n + world.x_m) / (n + 1.0) * 1000.0).round() / 1000.0;
                existing.pos_map.y_m = ((existing.pos_map.y_m * n + world.y_m) / (n + 1.0) * 1000.0).round() / 1000.0;
                existing.pos_map.z_m = ((existing.pos_map.z_m * n + world.z_m) / (n + 1.0) * 1000.0).round() / 1000.0;
                if proj.confidence > existing.confidence {
                    existing.confidence = proj.confidence;
                    if let Some(jpg) = frame_jpeg {
                        existing.best_crop_bytes = Some(jpg.to_vec());
                    }
                }
                existing.observations.push(obs);
                existing.updated_at_ms = now_ms;
            } else {
                self.next_seq += 1;
                let slug: String = label_norm
                    .chars()
                    .map(|c| if c.is_ascii_alphanumeric() { c } else { '_' })
                    .take(20)
                    .collect();
                let object_id = format!("obj_{}_{}", slug.trim_matches('_'), self.next_seq);
                self.objects.push(StagedSemanticObject {
                    object_id,
                    label: proj.detection.label.trim().to_string(),
                    category: if proj.detection.category.trim().is_empty() {
                        "object".into()
                    } else {
                        proj.detection.category.trim().to_string()
                    },
                    attributes: proj.detection.attributes.clone(),
                    pos_map: world,
                    size_m: [
                        proj.base_pose.size_x_m,
                        proj.base_pose.size_y_m,
                        proj.base_pose.size_z_m,
                    ],
                    confidence: proj.confidence,
                    observations: vec![obs],
                    best_crop_bytes: frame_jpeg.map(|b| b.to_vec()),
                    updated_at_ms: now_ms,
                });
            }
        }
    }

    /// Re-project all staged objects onto AimDK's loop-closure-optimized `frame_poses.txt`
    /// and compute collision-free `approach_pose` using `occupancy_map.png` + `GridMapTransform`.
    pub fn finalize_for_map(
        &self,
        map_id: u64,
        tum_poses: &[TumPoseSample],
        occ_png: Option<&OccupancyPng>,
        tf: Option<GridMapTransform>,
        crops_dir: Option<&std::path::Path>,
    ) -> Vec<SemanticObjectRecord> {
        let mut out = Vec::with_capacity(self.objects.len());
        for st in &self.objects {
            let mut sx = 0.0;
            let mut sy = 0.0;
            let mut sz = 0.0;
            let mut wsum = 0.0;
            let mut reproj_hits = 0usize;

            if !tum_poses.is_empty() {
                for obs in &st.observations {
                    if let Some(opt_pose) = interpolate_tum_pose(tum_poses, obs.stamp_sec) {
                        let p = base_to_map(opt_pose, obs.base_pose);
                        let w = obs.score.max(0.1);
                        sx += p.x_m * w;
                        sy += p.y_m * w;
                        sz += p.z_m * w;
                        wsum += w;
                        reproj_hits += 1;
                    }
                }
            }

            let (final_pose, reprojected) = if reproj_hits > 0 && wsum > 0.0 {
                (
                    MapWorldPose {
                        x_m: ((sx / wsum) * 1000.0).round() / 1000.0,
                        y_m: ((sy / wsum) * 1000.0).round() / 1000.0,
                        z_m: ((sz / wsum) * 1000.0).round() / 1000.0,
                        yaw_rad: st.pos_map.yaw_rad,
                    },
                    true,
                )
            } else {
                (st.pos_map, false)
            };

            let approach_pose = compute_approach_pose(final_pose, occ_png, tf);
            let mut best_crop_path = None;
            if let (Some(dir), Some(bytes)) = (crops_dir, &st.best_crop_bytes) {
                let _ = std::fs::create_dir_all(dir);
                let p = dir.join(format!("{}.jpg", st.object_id));
                if std::fs::write(&p, bytes).is_ok() {
                    best_crop_path = Some(p.to_string_lossy().into_owned());
                }
            }

            out.push(SemanticObjectRecord {
                crop_url: format!("/v1/x2/maps/{map_id}/objects/{}/crop.jpg", st.object_id),
                object_id: st.object_id.clone(),
                map_id,
                label: st.label.clone(),
                category: st.category.clone(),
                attributes: st.attributes.clone(),
                pos_map: final_pose,
                size_m: st.size_m,
                approach_pose,
                confidence: (st.confidence * 1000.0).round() / 1000.0,
                obs_count: st.observations.len() as u32,
                reprojected,
                best_crop_path,
                updated_at_ms: st.updated_at_ms,
            });
        }
        out
    }
}

/// Find a safe standing `approach_pose` at `~0.75 m` from the object facing toward it.
pub fn compute_approach_pose(
    obj: MapWorldPose,
    occ_png: Option<&OccupancyPng>,
    tf: Option<GridMapTransform>,
) -> Option<MapWorldPose> {
    if let (Some(png), Some(tr)) = (occ_png, tf) {
        // Search 16 bearings around object at 0.75 m, then 1.0 m for a free pixel with clearance
        for &radius in &[APPROACH_STANDOFF_M, 1.0, 0.55] {
            for k in 0..16 {
                let ang = (k as f64) * std::f64::consts::TAU / 16.0;
                let cx = obj.x_m + radius * ang.cos();
                let cy = obj.y_m + radius * ang.sin();
                let px = tr.world_to_pixel(MapWorldPose {
                    x_m: cx,
                    y_m: cy,
                    z_m: 0.0,
                    yaw_rad: 0.0,
                });
                let u = px.u.round() as i32;
                let v = px.v.round() as i32;
                // Require 3x3 free neighborhood (~15cm clearance around candidate center)
                let mut clear = true;
                for dv in -2..=2 {
                    for du in -2..=2 {
                        if !png.is_free(u + du, v + dv) {
                            clear = false;
                            break;
                        }
                    }
                    if !clear {
                        break;
                    }
                }
                if clear {
                    let yaw_to_obj = (obj.y_m - cy).atan2(obj.x_m - cx);
                    return Some(MapWorldPose {
                        x_m: (cx * 1000.0).round() / 1000.0,
                        y_m: (cy * 1000.0).round() / 1000.0,
                        z_m: 0.0,
                        yaw_rad: (yaw_to_obj * 1000.0).round() / 1000.0,
                    });
                }
            }
        }
    }
    // Fallback when occupancy PNG is unavailable: step back toward origin by 0.75 m
    let r = (obj.x_m * obj.x_m + obj.y_m * obj.y_m).sqrt();
    let (ax, ay) = if r > APPROACH_STANDOFF_M {
        let s = (r - APPROACH_STANDOFF_M) / r;
        (obj.x_m * s, obj.y_m * s)
    } else {
        (0.0, 0.0)
    };
    let yaw_to_obj = (obj.y_m - ay).atan2(obj.x_m - ax);
    Some(MapWorldPose {
        x_m: (ax * 1000.0).round() / 1000.0,
        y_m: (ay * 1000.0).round() / 1000.0,
        z_m: 0.0,
        yaw_rad: (yaw_to_obj * 1000.0).round() / 1000.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use edge_core::x2_nav::Detection2D;
    use serde_json::json;

    #[test]
    fn dedup_and_global_tum_reprojection() {
        let mut mapper = SemanticMapper::default();
        let det = Detection2D {
            label: "sofa".into(),
            category: "furniture".into(),
            bbox_xyxy: [200.0, 300.0, 800.0, 700.0],
            normalized: true,
            score: 0.85,
            attributes: json!({"color": "gray"}),
        };
        let proj = VisualProjectedObject {
            detection: det,
            base_pose: BaseLinkPose3D {
                x_m: 2.0,
                y_m: 0.0,
                z_m: 0.5,
                size_x_m: 0.8,
                size_y_m: 1.8,
                size_z_m: 0.8,
                yaw_rad: 0.0,
            },
            depth_m: 2.0,
            source: "lidar_ray_cone".into(),
            confidence: 0.85,
        };
        // Two views of the same sofa -> deduplicated into 1 object
        mapper.ingest_projected(
            100.0,
            "front_center",
            MapWorldPose { x_m: 0.0, y_m: 0.0, z_m: 0.0, yaw_rad: 0.0 },
            &[proj.clone()],
            None,
            1000,
        );
        mapper.ingest_projected(
            101.0,
            "front_center",
            MapWorldPose { x_m: 0.1, y_m: 0.0, z_m: 0.0, yaw_rad: 0.0 },
            &[proj],
            None,
            2000,
        );
        assert_eq!(mapper.objects.len(), 1);
        assert_eq!(mapper.objects[0].observations.len(), 2);

        // Simulate SLAM loop-closure shifting the trajectory by +0.5m in X
        let tum = vec![
            TumPoseSample {
                stamp_sec: 100.0,
                pose: MapWorldPose { x_m: 0.5, y_m: 0.0, z_m: 0.0, yaw_rad: 0.0 },
            },
            TumPoseSample {
                stamp_sec: 101.0,
                pose: MapWorldPose { x_m: 0.6, y_m: 0.0, z_m: 0.0, yaw_rad: 0.0 },
            },
        ];
        let finalized = mapper.finalize_for_map(42, &tum, None, None, None);
        assert_eq!(finalized.len(), 1);
        assert!(finalized[0].reprojected);
        assert!((finalized[0].pos_map.x_m - 2.55).abs() < 0.02);
        assert!(finalized[0].approach_pose.is_some());
    }
}
