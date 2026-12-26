use crate::skills::schema::{LoadedSkill, SkillDocEntry, SkillFrontmatter, SkillToolDef};
use serde_json::{json, Value};
use std::{
    collections::BTreeMap,
    fs,
    path::{Component, Path, PathBuf},
};

const MAX_READ_SKILL_BYTES: usize = 16 * 1024;

pub struct SkillRegistry {
    skills_dir: PathBuf,
    skills: BTreeMap<String, LoadedSkill>,
    docs: BTreeMap<String, SkillDocEntry>,
}

impl SkillRegistry {
    pub fn load_from_dir(root: &Path, capabilities: &Value) -> Result<Self, String> {
        let mut skills = BTreeMap::new();
        let mut dir_to_skill: BTreeMap<String, (String, bool)> = BTreeMap::new();

        if root.is_dir() {
            for entry in fs::read_dir(root).map_err(|e| format!("read_skills_dir: {e}"))? {
                let entry = entry.map_err(|e| e.to_string())?;
                let dir = entry.path();
                if !dir.is_dir() {
                    continue;
                }
                let md = dir.join("SKILL.md");
                if !md.is_file() {
                    continue;
                }
                let raw = fs::read_to_string(&md).map_err(|e| format!("{}: {e}", md.display()))?;
                let (meta, body) = parse_skill_md(&raw)?;
                let unmet = unmet_capabilities(&meta.required_capabilities, capabilities);
                let active = unmet.is_empty();
                if let Some(dir_name) = dir.file_name().and_then(|s| s.to_str()) {
                    dir_to_skill.insert(dir_name.to_string(), (meta.name.clone(), active));
                }
                skills.insert(
                    meta.name.clone(),
                    LoadedSkill {
                        meta,
                        body,
                        dir,
                        active,
                        unmet_capabilities: unmet,
                    },
                );
            }
        }

        let mut docs = BTreeMap::new();
        if root.is_dir() {
            collect_markdown_docs(root, root, &skills, &dir_to_skill, &mut docs)?;
        }

        Ok(Self {
            skills_dir: root.to_path_buf(),
            skills,
            docs,
        })
    }

    pub fn skills_dir(&self) -> &Path {
        &self.skills_dir
    }

    pub fn loaded_summary(&self) -> Vec<Value> {
        self.skills
            .values()
            .map(|s| {
                let docs_count = self
                    .docs
                    .values()
                    .filter(|d| d.skill.as_deref() == Some(s.meta.name.as_str()))
                    .count();
                json!({
                    "name": s.meta.name,
                    "description": s.meta.description,
                    "robot": s.meta.robot,
                    "active": s.active,
                    "required_capabilities": s.meta.required_capabilities,
                    "unmet_capabilities": s.unmet_capabilities,
                    "tools": s.meta.tools.iter().map(|t| &t.name).collect::<Vec<_>>(),
                    "docs_count": docs_count,
                })
            })
            .collect()
    }

    pub fn list_skills_json(&self) -> Value {
        let items: Vec<Value> = self
            .docs
            .values()
            .map(|d| {
                json!({
                    "path": d.path,
                    "skill": d.skill,
                    "kind": d.kind,
                    "active": d.active,
                    "summary": d.summary,
                    "bytes": d.bytes,
                    "sha256": d.sha256,
                })
            })
            .collect();
        json!({
            "ok": true,
            "count": items.len(),
            "skills": items,
        })
    }

    pub fn read_skill_json(&self, requested: &str) -> Result<Value, String> {
        let norm = normalize_rel_skill_path(requested)?;
        let resolved = if self.docs.contains_key(&norm) {
            norm
        } else {
            let candidate_skill_md = format!("{norm}/SKILL.md");
            let candidate_md = format!("{norm}.md");
            if self.docs.contains_key(&candidate_skill_md) {
                candidate_skill_md
            } else if self.docs.contains_key(&candidate_md) {
                candidate_md
            } else {
                return Err(format!("skill_not_found:{requested}"));
            }
        };

        let entry = self
            .docs
            .get(&resolved)
            .ok_or_else(|| format!("skill_not_found:{requested}"))?;

        let root_canon = fs::canonicalize(&self.skills_dir)
            .map_err(|e| format!("skills_root_unavailable:{e}"))?;
        let full = self.skills_dir.join(&resolved);
        let meta = fs::symlink_metadata(&full).map_err(|e| format!("read_skill_stat:{e}"))?;
        if meta.file_type().is_symlink() {
            return Err("skill_symlink_rejected".into());
        }
        let full_canon = fs::canonicalize(&full).map_err(|e| format!("read_skill_path:{e}"))?;
        if !full_canon.starts_with(&root_canon) {
            return Err("skill_path_outside_root".into());
        }

        let raw = fs::read(&full_canon).map_err(|e| format!("read_skill_io:{e}"))?;
        let sha256 = sha256_hex(&raw);
        let truncated = raw.len() > MAX_READ_SKILL_BYTES;
        let slice = if truncated {
            &raw[..MAX_READ_SKILL_BYTES]
        } else {
            &raw[..]
        };
        let content = String::from_utf8_lossy(slice).into_owned();

        Ok(json!({
            "ok": true,
            "path": entry.path,
            "skill": entry.skill,
            "kind": entry.kind,
            "active": entry.active,
            "bytes": raw.len(),
            "truncated": truncated,
            "sha256": sha256,
            "content": content,
        }))
    }

    /// Compact routing index injected into system context so the agent knows which
    /// on-demand skills exist without bloating the prompt with full manuals.
    pub fn skill_index_prompt(&self) -> String {
        self.skill_index_prompt_with_loaded(&[])
    }

    pub fn skill_index_prompt_with_loaded(&self, loaded_paths: &[String]) -> String {
        if self.docs.is_empty() {
            return String::new();
        }
        let loaded_set: std::collections::BTreeSet<&str> =
            loaded_paths.iter().map(|s| s.as_str()).collect();
        let mut out = String::from(
            "如需查阅尚未加载的专项手册，可按需调用 `read_skill(path)`（每篇读一次即常驻本会话上下文，已加载的无需重复读取）；不确定目录时调 `list_skills()`。\n",
        );
        if !loaded_set.is_empty() {
            let list: Vec<&str> = loaded_set.iter().copied().collect();
            out.push_str(&format!(
                "- 当前会话已加载（已在上下文中，无需重复 `read_skill`）: {}\n",
                list.join(", ")
            ));
        }
        if self.docs.contains_key("index.md") {
            let mark = if loaded_set.contains("index.md") { " [已加载]" } else { "" };
            out.push_str(&format!("- `index.md`{mark}: 商超操作技能总路由表\n"));
        }
        for s in self.skills.values() {
            if !s.active {
                continue;
            }
            let dir_name = s
                .dir
                .file_name()
                .and_then(|n| n.to_str())
                .unwrap_or(s.meta.name.as_str());
            let rel_path = format!("{dir_name}/SKILL.md");
            let mark = if loaded_set.contains(rel_path.as_str()) {
                " [已加载]"
            } else {
                ""
            };
            let desc = compact_one_line(&s.meta.description, 110);
            out.push_str(&format!("- `{rel_path}`{mark}: {desc}\n"));
        }
        let refs: Vec<String> = self
            .docs
            .values()
            .filter(|d| d.active && d.kind == "reference")
            .map(|d| {
                if loaded_set.contains(d.path.as_str()) {
                    format!("{} [已加载]", d.path)
                } else {
                    d.path.clone()
                }
            })
            .collect();
        if !refs.is_empty() {
            out.push_str(&format!(
                "- 深度参考文档（按需 `read_skill`）: {}\n",
                refs.join(", ")
            ));
        }
        out
    }

    pub fn match_active_skill(
        &self,
        active_task: Option<&Value>,
        user_hint: Option<&str>,
    ) -> Option<&LoadedSkill> {
        let goal = active_task
            .and_then(|t| t["goal"].as_str())
            .filter(|s| !s.trim().is_empty())
            .or(user_hint)
            .unwrap_or("")
            .to_lowercase();

        if goal.contains("货架") || goal.contains("超市") || goal.contains("商超") || goal.contains("拿一瓶") {
            if let Some(s) = self.skills.get("x2-supermarket-fetch").filter(|s| s.active) {
                return Some(s);
            }
        }
        if goal.contains("放回") || goal.contains("放下") || goal.contains("放置") || goal.contains("购物篮") {
            if let Some(s) = self.skills.get("placement-and-engagement").filter(|s| s.active) {
                return Some(s);
            }
        }
        if goal.contains("归位") || goal.contains("复位") || goal.contains("收臂") || goal.contains("站立") {
            if let Some(s) = self.skills.get("return-to-start").filter(|s| s.active) {
                return Some(s);
            }
        }
        if goal.contains("走") || goal.contains("转") || goal.contains("移动") || goal.contains("前进") || goal.contains("后退") {
            if let Some(s) = self.skills.get("x2-locomotion").filter(|s| s.active) {
                return Some(s);
            }
        }
        self.skills
            .get("x2-ik-manipulation")
            .filter(|s| s.active)
            .or_else(|| self.skills.get("evidence-driven-gripper").filter(|s| s.active))
            .or_else(|| self.skills.values().find(|s| s.active))
            .or_else(|| self.skills.values().next())
    }

    /// OpenAI Function-Calling JSON schemas for all X2 perception, manipulation, IK, locomotion, memory, skill, and lifecycle tools.
    pub fn tool_schemas(&self) -> Vec<Value> {
        vec![
            fn_schema(
                "list_skills",
                "只读列出当前灵犀 X2 商超技能库中所有可按需查阅的 SKILL.md 与 references/*.md 路径、简介和激活状态。",
                json!({ "type": "object", "properties": {} }),
            ),
            fn_schema(
                "read_skill",
                "只读按需读取指定技能手册或深度参考文档（例如 'evidence-driven-gripper/SKILL.md'、'grasp-geometry/SKILL.md'、'motion-recovery/SKILL.md'、'tool-selection/references/rgb-grounding.md'）。遇到定位歧义、抓空滑落、不可达移步、碰撞/IK拒绝、放置或收臂复位前应主动查阅。",
                json!({
                    "type": "object",
                    "properties": {
                        "path": {
                            "type": "string",
                            "description": "相对 skills 根目录的 Markdown 路径（如 'grasp-geometry/SKILL.md' 或技能名简写 'grasp-geometry'）"
                        }
                    },
                    "required": ["path"]
                }),
            ),
            fn_schema(
                "x2_calibrate_cameras",
                "动态视觉标定码检测与手眼/多目外参标定工具。支持：inspect（只读诊断多目误差与标定码尺寸）、align_head（零运动对齐头部多目外参）、auto_8pt_hand_eye（方式1：夹爪持码自动走8个安全空中位姿，用腰部+头部+双臂实测FK求解挂接于 head_pitch_link 的 6-DOF 外参，重投影残差 <= max_reproj_px 才持久化生效）、touch_hand_eye（基于当前指尖轻触标定码的关节反馈求解手眼外参）、wrist_eye_in_hand（采集腕部 D405 视角样本求解眼在手上外参）。",
                json!({
                    "type": "object",
                    "properties": {
                        "mode": {
                            "type": "string",
                            "enum": ["status", "save_params", "inspect", "align_head", "auto_8pt_hand_eye", "auto_5pt_wrist_eye_in_hand", "touch_hand_eye", "wrist_eye_in_hand"],
                            "description": "标定模式：status=只读查看标定就绪度与物理参数；save_params=保存实测TCP/码边长/瓶心补偿；inspect=只读检测与误差诊断；align_head=零运动对齐头部多目外参；auto_8pt_hand_eye=夹爪持码自动8点6-DOF头眼自标定；auto_5pt_wrist_eye_in_hand=标定码平放桌面自动5姿腕部D405眼在手上标定；touch_hand_eye=指尖轻触手眼标定；wrist_eye_in_hand=单次腕部视角采样"
                        },
                        "arm": {
                            "type": "string",
                            "enum": ["left", "right"],
                            "description": "可选：用于 auto_8pt_hand_eye / touch_hand_eye / wrist_eye_in_hand 的手臂，默认 right"
                        },
                        "tag_size_mm": {
                            "type": "number",
                            "description": "推荐在 auto_8pt_hand_eye 时填入尺子实测的标定码黑框边长（毫米）；省略则自动由双目动态测算"
                        },
                        "max_vel_rad_s": {
                            "type": "number",
                            "description": "可选：auto_8pt_hand_eye 最大关节角速度 rad/s（默认 0.35）"
                        },
                        "max_reproj_px": {
                            "type": "number",
                            "description": "可选：auto_8pt_hand_eye 保存前的重投影 RMS 残差门禁（像素，默认 4.0）"
                        },
                        "reset_samples": {
                            "type": "boolean",
                            "description": "可选：清空此前累计的手眼/腕部标定样本重新采集"
                        },
                        "tcp_offset_z_mm": {
                            "type": "number",
                            "description": "可选：实测 wrist_roll_link 到 OmniPicker 指尖合拢中心的物理长度（毫米，如 155），设置后会持久化写入标定文件"
                        }
                    },
                    "required": ["mode"]
                }),
            ),
            fn_schema(
                "x2_ik_locate_target",
                "纯头部双目稠密立体视觉 3D 精确物体定位（只读，不依赖脚部 RGB-D）。【重要】务必优先传入 camera='stereo_left' 并直接从 stereo_left 网格图读出 norm1000_point=[u,v] 与 norm1000_bbox=[x1,y1,x2,y2]（stereo_left 具备出厂精准鱼眼畸变内参且与双目稠密深度图直接像素对齐，Z 轴高度远比估算针孔参数的 front_center 精准！）。本地运行全图 StereoSGBM+WLS 稠密双目深度、LRC 校验与抬臂自遮挡过滤，低置信度时 fail-closed 拒绝输出错误坐标。",
                json!({
                    "type": "object",
                    "properties": {
                        "target": { "type": "string", "description": "目标物品名称或描述，例如 '矿泉水' 或 '瓶身中部标签处'" },
                        "camera": {
                            "type": "string",
                            "enum": ["stereo_left", "front_center", "stereo_right", "rgbd_rgb"],
                            "description": "主视角相机，强烈默认 'stereo_left'（具备出厂精准鱼眼内参，Z 轴最准，请直接从 stereo_left 网格读点）"
                        },
                        "norm1000_point": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 2,
                            "maxItems": 2,
                            "description": "主视角画面中目标特征点的归一化坐标 [u, v]（0..1000，左=0、右=1000、上=0、下=1000；抓瓶子时瞄准瓶身中部标签处）"
                        },
                        "norm1000_bbox": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 4,
                            "maxItems": 4,
                            "description": "主视角画面中目标包围框 [x1, y1, x2, y2]（0..1000），用于在稠密双目深度图中提取目标前景腰带 ROI"
                        },
                        "pixel": {
                            "type": "array",
                            "items": { "type": "integer" },
                            "minItems": 2,
                            "maxItems": 2,
                            "description": "可选：直接像素坐标 [u, v]"
                        }
                    },
                    "required": ["target"]
                }),
            ),
            fn_schema(
                "x2_ik_run_grasp",
                "从腰间后肘水平准备姿（ready_pick）出发的水平直进无碰撞 7-DOF IK 抓取工具（不使用 top_down 下压）。强烈推荐【两阶段腕眼闭环】：1) 先传 stage='pre_grasp' 沿水平方向把张开的夹爪平稳送到目标前 8~10cm 停住；2) 看下一轮自动附带的 wrist_{arm}_rgb（绿色十字 GRASP(500,450) 为两指抓口正中心），如有 2~4cm 偏差先用 x2_arm_reach_pose(delta_base=..., claw=1.0) 水平对正瓶身；3) 确认瓶身进入两指正中央后再调 stage='close_lift' 原地闭合、校验真抓稳并抬起（若空抓会自动原地张爪停住不抬高撤回！）。也可传 stage='full' 一次串联执行。",
                json!({
                    "type": "object",
                    "properties": {
                        "stage": {
                            "type": "string",
                            "enum": ["pre_grasp", "close_lift", "full"],
                            "description": "抓取阶段（强烈推荐两阶段腕眼闭环）：'pre_grasp'=水平移到目标前8~10cm停住看腕部准星；'close_lift'=在当前已对准位原地闭合+校验抓稳+抬起（无需point_base）；'full'=一次完整执行（空抓也会原地张爪停住）"
                        },
                        "point_base": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 3,
                            "maxItems": 3,
                            "description": "stage='pre_grasp' 或 'full' 时必需：来自 x2_ik_locate_target 的 base_link 3D 抓取点 [x, y, z]（米）；stage='close_lift' 时可省略"
                        },
                        "arm": {
                            "type": "string",
                            "enum": ["left", "right"],
                            "description": "必需：抓取手臂，通常与 x2_ik_locate_target 返回的 recommended_arm 一致（y>=0 用 left，y<0 用 right）；若某侧外侧有墙/门框阻挡，可主动改用另一侧手臂"
                        },
                        "approach": {
                            "type": "string",
                            "enum": ["auto", "front", "inward", "outward"],
                            "description": "可选：水平接近策略。默认 auto 优先正面水平直进 front（从腰间后肘准备姿平推套住瓶身）；遇侧墙/邻近障碍时可选 inward 或 outward"
                        },
                        "via_points_base": {
                            "type": "array",
                            "items": {
                                "type": "array",
                                "items": { "type": "number" },
                                "minItems": 3,
                                "maxItems": 3
                            },
                            "description": "可选：自定义中间途径 3D 路点序列 [[x,y,z], ...]（米），规划器将按顺序经过这些安全路点再水平接近抓取"
                        },
                        "max_vel_rad_s": { "type": "number", "description": "可选：最大关节速度 rad/s，默认 0.5" }
                    },
                    "required": ["arm"]
                }),
            ),
            fn_schema(
                "x2_ik_run_place",
                "基于 Depth + 3D LiDAR 避障地图的多阶段无碰撞安全放置工具（自动：高位平移至放置点上方 → 垂直平稳下放 → 张开夹爪松手 → 垂直抬离物体 → 高净空安全撤回）。严禁直接用单步 reach 往下砸或扫撞箱子。",
                json!({
                    "type": "object",
                    "properties": {
                        "point_base": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 3,
                            "maxItems": 3,
                            "description": "必需：base_link 下的目标放置点 [x, y, z]（米，通常为原抓取点或桌面目标点）"
                        },
                        "arm": {
                            "type": "string",
                            "enum": ["left", "right"],
                            "description": "必需：正在持物的手臂（left 或 right）"
                        },
                        "max_vel_rad_s": { "type": "number", "description": "可选：最大关节速度 rad/s，默认 0.45" }
                    },
                    "required": ["point_base", "arm"]
                }),
            ),
            fn_schema(
                "x2_observe_scene",
                "可选辅助只读场景分析工具：多模态主模型每轮已自带实时前视/深度/腕部画面，通常无需调用此工具；仅当当前模型不支持视觉输入、或需要无网格高清复核时按需调用。",
                json!({
                    "type": "object",
                    "properties": {
                        "target": {
                            "type": "string",
                            "description": "可选：重点关注的目标物品描述"
                        }
                    }
                }),
            ),
            fn_schema(
                "x2_arm_gesture",
                "执行灵犀 X2 预定义安全手部/手臂动作（自动切入 upper_body 并以平滑 14 维序列执行）。适用于：举右手、举左手、举双手、挥右手、挥左手、握手、张开双臂、安全收臂、抓取准备姿。",
                json!({
                    "type": "object",
                    "properties": {
                        "gesture": {
                            "type": "string",
                            "enum": ["raise_right", "raise_left", "raise_both", "wave_right", "wave_left", "handshake_right", "open_arms", "stow", "ready_pick"],
                            "description": "动作名称"
                        },
                        "max_vel_rad_s": {
                            "type": "number",
                            "description": "最大关节角速度 rad/s，默认 0.5，范围 0.1~1.0"
                        }
                    },
                    "required": ["gesture"]
                }),
            ),
            fn_schema(
                "x2_hand_claw_control",
                "控制灵犀 X2 左右手 OmniPicker 夹爪开合（0.0=完全闭合, 1.0=完全张开）。自动确保处于 upper_body 模式。",
                json!({
                    "type": "object",
                    "properties": {
                        "left_claw": { "type": "number", "description": "左夹爪目标开度 [0.0, 1.0]，不操作左爪则省略" },
                        "right_claw": { "type": "number", "description": "右夹爪目标开度 [0.0, 1.0]，不操作右爪则省略" }
                    }
                }),
            ),
            fn_schema(
                "x2_upper_body_preset",
                "下发上肢标准预设姿态（hold=保持当前, stow=安全收臂, ready_pick=腰间后肘水平抓取准备姿并张开双爪，腕部D405正视前方桌面）。",
                json!({
                    "type": "object",
                    "properties": {
                        "preset": { "type": "string", "enum": ["hold", "stow", "ready_pick"] }
                    },
                    "required": ["preset"]
                }),
            ),
            fn_schema(
                "x2_reset_neutral_stand",
                "一键恢复中位站姿（含手部/头部复位）：先将双臂平滑收回中位自然下垂姿、头部回正、双爪张开，再可靠切回 STAND_DEFAULT 站立模式（解决上肢模式切回站立忙态问题）。注意：持物时严禁调用，否则会松爪掉落。",
                json!({ "type": "object", "properties": {} }),
            ),
            fn_schema(
                "x2_arm_reach_pose",
                "通过 7-DOF 逆运动学 (IK) 求解全部 14 维手臂关节角，将左臂或右臂末端移动到 base_link 下的绝对 3D 坐标 [x,y,z] 或相对当前末端位移 [dx,dy,dz]（单位米，+x向前、+y向左、+z向上）。",
                json!({
                    "type": "object",
                    "properties": {
                        "arm": { "type": "string", "enum": ["left", "right"], "description": "要移动的手臂" },
                        "point_base": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 3,
                            "maxItems": 3,
                            "description": "base_link(骨盆系)绝对目标点 [x, y, z]（米），参考范围 x∈[0.10,0.595], y∈[-0.55,0.55], z∈[-0.12,0.72]"
                        },
                        "delta_base": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 3,
                            "maxItems": 3,
                            "description": "相对当前末端位置的增量 [dx, dy, dz]（米），例如往前伸10cm为 [0.10, 0.0, 0.0]，抬高12cm为 [0.0, 0.0, 0.12]"
                        },
                        "via_points_base": {
                            "type": "array",
                            "items": {
                                "type": "array",
                                "items": { "type": "number" },
                                "minItems": 3,
                                "maxItems": 3
                            },
                            "description": "可选：连续多路点 IK 移动序列 [[x,y,z], ...]（米），机械臂将依次平滑经过这些中间点再抵达最终目标"
                        },
                        "claw": { "type": "number", "description": "可选：同步设置该侧夹爪开度 [0.0, 1.0]" },
                        "max_vel_rad_s": { "type": "number", "description": "可选：最大角速度 rad/s，默认 0.5" }
                    },
                    "required": ["arm"]
                }),
            ),
            fn_schema(
                "x2_head_look",
                "控制灵犀 X2 头部偏航 (yaw) 与俯仰 (pitch) 角度（弧度）。yaw∈[-0.36, 0.36] 正值向左看；pitch∈[-0.38, 0.38] 正值低头、负值抬头。",
                json!({
                    "type": "object",
                    "properties": {
                        "yaw_rad": { "type": "number", "description": "头部偏航角 [-0.366, 0.366]" },
                        "pitch_rad": { "type": "number", "description": "头部俯仰角 [-0.3838, 0.3838]" }
                    },
                    "required": ["yaw_rad", "pitch_rad"]
                }),
            ),
            fn_schema(
                "x2_set_mode",
                "切换灵犀 X2 控制模式：stand (站立/移动)、upper_body (上肢与夹爪控制)、head_only (仅头部)。",
                json!({
                    "type": "object",
                    "properties": {
                        "mode": { "type": "string", "enum": ["stand", "upper_body", "head_only"] }
                    },
                    "required": ["mode"]
                }),
            ),
            fn_schema(
                "x2_locomotion_move",
                "平地移动或原地转向原语（自动先切回 stand 收臂，内置 20Hz LiDAR+RGB-D 前向自动刹车 AEB，遇障提前留出安全抓取净空并等待双足停稳回 STAND_DEFAULT；后退/侧移/转向随时可用不受前障拦截）。+vx 前进、-vx 后退、+vy 左移、+wz 左转。实测步进参数：前进/后退 |vx|=0.25~0.35 m/s，侧移 |vy|>=0.50 m/s，原地转向 |wz|=0.75~0.85 rad/s。",
                json!({
                    "type": "object",
                    "properties": {
                        "vx_m_s": { "type": "number", "description": "前后速度 m/s，范围 [-0.4, 0.4]（前进推荐 0.25~0.35）" },
                        "vy_m_s": { "type": "number", "description": "左右速度 m/s，范围 [-0.6, 0.6]（侧移推荐 |vy|>=0.50）" },
                        "wz_rad_s": { "type": "number", "description": "转向角速度 rad/s，范围 [-0.90, 0.90]（原地转向实测需 |wz|=0.75~0.85 才转动）" },
                        "duration_s": { "type": "number", "description": "持续时长（秒），范围 [0.2, 6.0]" }
                    },
                    "required": ["duration_s"]
                }),
            ),
            fn_schema(
                "x2_get_robot_state",
                "读取灵犀 X2 当前模式、可写权限、阻塞项、14 维手臂关节与夹爪实时反馈。",
                json!({ "type": "object", "properties": {} }),
            ),
            fn_schema(
                "x2_list_maps",
                "列出灵犀 X2 本地已保存的 3D/2D 地图列表（map_id、map_name、语义物体数量、是否已定位）。",
                json!({ "type": "object", "properties": {} }),
            ),
            fn_schema(
                "x2_query_map_objects",
                "查询指定地图中通过视觉+激光雷达构建并存储的 3D 语义物体清单，支持按名称/类别/属性过滤。",
                json!({
                    "type": "object",
                    "properties": {
                        "map_id": { "type": "integer", "description": "地图 ID（可从 x2_list_maps 获取）" },
                        "query": { "type": "string", "description": "可选：关键词过滤，例如 chair / 饮水机 / sofa" }
                    },
                    "required": ["map_id"]
                }),
            ),
            fn_schema(
                "x2_navigate_to_pose",
                "使用 AimDK Business PNC 自主避障导航到已定位地图中的指定 2D 位姿 (x_m, y_m, yaw_rad)。",
                json!({
                    "type": "object",
                    "properties": {
                        "map_id": { "type": "integer", "description": "当前已重定位的地图 ID" },
                        "x_m": { "type": "number", "description": "目标 map 坐标系 X（米）" },
                        "y_m": { "type": "number", "description": "目标 map 坐标系 Y（米）" },
                        "yaw_rad": { "type": "number", "description": "目标朝向角（弧度），默认 0" },
                        "radius_m": { "type": "number", "description": "到点容差半径 [0.25, 5.0]，默认 0.35" },
                        "max_speed_m_s": { "type": "number", "description": "最大导航速度 [0.1, 0.8]，默认 0.5" }
                    },
                    "required": ["map_id", "x_m", "y_m"]
                }),
            ),
            fn_schema(
                "x2_navigate_to_object",
                "在指定地图的 3D 语义物体库中检索目标物体并自主导航至其安全接近点。",
                json!({
                    "type": "object",
                    "properties": {
                        "map_id": { "type": "integer", "description": "当前已重定位的地图 ID" },
                        "object_id": { "type": "string", "description": "可选：精确物体 ID" },
                        "query": { "type": "string", "description": "可选：物体名称或属性关键词" },
                        "max_speed_m_s": { "type": "number", "description": "最大导航速度 [0.1, 0.8]，默认 0.5" }
                    },
                    "required": ["map_id"]
                }),
            ),
            fn_schema(
                "x2_start_explore_mapping",
                "启动封闭空间自主探索建图与 3D 语义物体标注，探索完毕自动返回原点闭环保存地图。",
                json!({
                    "type": "object",
                    "properties": {
                        "map_name": { "type": "string", "description": "要保存的地图名称（仅字母数字下划线短横线）" },
                        "fence_bounds_m": {
                            "type": "array",
                            "items": { "type": "number" },
                            "minItems": 4,
                            "maxItems": 4,
                            "description": "探索安全电子围栏 [min_x, max_x, min_y, max_y]（米），默认 [-6,6,-6,6]"
                        },
                        "max_duration_s": { "type": "integer", "description": "最大探索时长（秒），默认 600" },
                        "enable_object_mapping": { "type": "boolean", "description": "是否启用 RGB+LiDAR 3D 物体识别入库，默认 true" }
                    },
                    "required": ["map_name"]
                }),
            ),
            fn_schema(
                "robot_stop",
                "立即触发安全急停并恢复站立（POST /v1/stop）。",
                json!({
                    "type": "object",
                    "properties": {
                        "reason": { "type": "string", "description": "停止原因" }
                    }
                }),
            ),
            fn_schema(
                "memory_get_item_fact",
                "从长期环境记忆查询商品/物品所在货架位置与库存数量。",
                json!({
                    "type": "object",
                    "properties": {
                        "item_name_or_id": { "type": "string", "description": "物品名称或 ID" }
                    },
                    "required": ["item_name_or_id"]
                }),
            ),
            fn_schema(
                "memory_get_person",
                "从长期人物记忆查询人物身份、角色与偏好。",
                json!({
                    "type": "object",
                    "properties": {
                        "person_ref": { "type": "string", "description": "姓名或称呼" }
                    },
                    "required": ["person_ref"]
                }),
            ),
            fn_schema(
                "finish_task",
                "当所有必需动作执行完毕并完成视觉+遥测复核，或确认物理阻塞无法继续时调用，结构化结束当前任务（切勿输出自然语言文本）。",
                json!({
                    "type": "object",
                    "properties": {
                        "status": { "type": "string", "enum": ["completed", "failed", "blocked", "cancelled"] },
                        "summary": { "type": "string", "description": "简短结构化结果摘要（仅供审计日志记录）" }
                    },
                    "required": ["status", "summary"]
                }),
            ),
        ]
    }
}

fn collect_markdown_docs(
    root: &Path,
    dir: &Path,
    skills: &BTreeMap<String, LoadedSkill>,
    dir_to_skill: &BTreeMap<String, (String, bool)>,
    out: &mut BTreeMap<String, SkillDocEntry>,
) -> Result<(), String> {
    let mut entries: Vec<PathBuf> = fs::read_dir(dir)
        .map_err(|e| format!("read_dir {}: {e}", dir.display()))?
        .filter_map(|e| e.ok().map(|x| x.path()))
        .collect();
    entries.sort();

    for path in entries {
        let Some(name) = path.file_name().and_then(|s| s.to_str()) else {
            continue;
        };
        if name.starts_with('.') || name == "__pycache__" || name == "tests" || name == "scripts" {
            continue;
        }
        let Ok(meta) = fs::symlink_metadata(&path) else {
            continue;
        };
        if meta.file_type().is_symlink() {
            continue;
        }
        if meta.is_dir() {
            collect_markdown_docs(root, &path, skills, dir_to_skill, out)?;
            continue;
        }
        if !meta.is_file() || path.extension().and_then(|s| s.to_str()) != Some("md") {
            continue;
        }
        let Ok(rel) = path.strip_prefix(root) else {
            continue;
        };
        let rel_str = rel
            .components()
            .filter_map(|c| match c {
                Component::Normal(os) => os.to_str(),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("/");
        if rel_str.is_empty() {
            continue;
        }
        let raw = fs::read(&path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let text = String::from_utf8_lossy(&raw);
        let top_dir = rel_str.split('/').next().unwrap_or("");
        let (skill_name, active) = if rel_str.contains('/') {
            if let Some((sn, act)) = dir_to_skill.get(top_dir) {
                (Some(sn.clone()), *act)
            } else {
                (None, true)
            }
        } else {
            (None, true)
        };
        let kind = if rel_str == "index.md" {
            "index"
        } else if name == "SKILL.md" {
            "skill"
        } else if rel_str.contains("/references/") {
            "reference"
        } else {
            "doc"
        };
        let summary = if name == "SKILL.md" {
            skill_name
                .as_deref()
                .and_then(|sn| skills.get(sn))
                .map(|s| compact_one_line(&s.meta.description, 140))
                .filter(|s| !s.is_empty())
                .unwrap_or_else(|| first_heading_summary(&text))
        } else {
            first_heading_summary(&text)
        };

        out.insert(
            rel_str.clone(),
            SkillDocEntry {
                path: rel_str,
                skill: skill_name,
                kind: kind.to_string(),
                active,
                summary,
                bytes: raw.len(),
                sha256: sha256_hex(&raw),
            },
        );
    }
    Ok(())
}

fn normalize_rel_skill_path(raw: &str) -> Result<String, String> {
    let trimmed = raw.trim().trim_start_matches("./");
    if trimmed.is_empty() || trimmed.starts_with('/') || trimmed.contains('\\') {
        return Err(format!("invalid_skill_path:{raw}"));
    }
    let mut parts = Vec::new();
    for seg in trimmed.split('/') {
        if seg.is_empty() || seg == "." {
            continue;
        }
        if seg == ".." {
            return Err(format!("invalid_skill_path:{raw}"));
        }
        parts.push(seg);
    }
    if parts.is_empty() {
        return Err(format!("invalid_skill_path:{raw}"));
    }
    Ok(parts.join("/"))
}

fn first_heading_summary(text: &str) -> String {
    for line in text.lines() {
        let t = line.trim();
        if let Some(h) = t.strip_prefix('#') {
            let clean = h.trim_start_matches('#').trim();
            if !clean.is_empty() {
                return compact_one_line(clean, 140);
            }
        }
    }
    for line in text.lines() {
        let t = line.trim();
        if !t.is_empty() && t != "---" {
            return compact_one_line(t, 140);
        }
    }
    String::new()
}

fn compact_one_line(s: &str, max_chars: usize) -> String {
    let single: String = s.split_whitespace().collect::<Vec<_>>().join(" ");
    if single.chars().count() <= max_chars {
        single
    } else {
        let mut cut: String = single.chars().take(max_chars.saturating_sub(1)).collect();
        cut.push('…');
        cut
    }
}

fn fn_schema(name: &str, description: &str, parameters: Value) -> Value {
    json!({
        "type": "function",
        "function": {
            "name": name,
            "description": description,
            "parameters": parameters
        }
    })
}

fn unmet_capabilities(required: &[String], caps: &Value) -> Vec<String> {
    let mut unmet = Vec::new();
    for req in required {
        let ok = match req.as_str() {
            "manipulation.arm_sequence" => caps["arm_joints"]
                .as_array()
                .is_some_and(|a| a.len() == 14),
            "vision.rgbd_rgb" => caps["vision_streams"]
                .as_array()
                .is_some_and(|vs| vs.iter().any(|v| v["id"] == "rgbd_rgb")),
            "vision.rgbd_depth_raw" => caps["depth_raw"]["raw_url"].is_string(),
            "locomotion" => caps["speed_bounds"].is_object(),
            _ => true,
        };
        if !ok {
            unmet.push(req.clone());
        }
    }
    unmet
}

/// Lightweight deterministic YAML Frontmatter parser for SKILL.md (zero external yaml crate needed).
pub fn parse_skill_md(raw: &str) -> Result<(SkillFrontmatter, String), String> {
    let trimmed = raw.trim_start_matches('\u{feff}');
    let rest = trimmed
        .strip_prefix("---")
        .ok_or_else(|| "SKILL.md missing opening --- frontmatter".to_string())?;
    let (fm, body) = rest
        .split_once("\n---")
        .ok_or_else(|| "SKILL.md missing closing --- frontmatter".to_string())?;

    let mut meta = SkillFrontmatter::default();
    let mut section = "";
    let mut cur_tool: Option<SkillToolDef> = None;

    for raw_line in fm.lines() {
        let line = raw_line.trim_end();
        if line.trim().is_empty() || line.trim_start().starts_with('#') {
            continue;
        }
        let indent = line.len() - line.trim_start().len();
        let content = line.trim();
        if indent == 0 {
            if let Some(t) = cur_tool.take() {
                meta.tools.push(t);
            }
            if let Some((k, v)) = content.split_once(':') {
                let key = k.trim();
                let val = unquote(v.trim());
                section = key;
                match key {
                    "name" => meta.name = val,
                    "description" => meta.description = val,
                    "robot" if !val.is_empty() => meta.robot = Some(val),
                    _ => {}
                }
            }
        } else {
            match section {
                "required_capabilities" => {
                    if let Some(item) = content.strip_prefix("- ") {
                        meta.required_capabilities.push(unquote(item.trim()));
                    }
                }
                "allowed-tools" | "allowed_tools" => {
                    if let Some(item) = content.strip_prefix("- ") {
                        meta.allowed_tools.push(unquote(item.trim()));
                    }
                }
                "tools" => {
                    if let Some(item) = content.strip_prefix("- ") {
                        if let Some(t) = cur_tool.take() {
                            meta.tools.push(t);
                        }
                        let mut t = SkillToolDef {
                            name: String::new(),
                            command: Vec::new(),
                            description: String::new(),
                        };
                        if let Some((k, v)) = item.split_once(':') {
                            if k.trim() == "name" {
                                t.name = unquote(v.trim());
                            }
                        }
                        cur_tool = Some(t);
                    } else if let Some(t) = cur_tool.as_mut() {
                        if let Some((k, v)) = content.split_once(':') {
                            match k.trim() {
                                "name" => t.name = unquote(v.trim()),
                                "description" => t.description = unquote(v.trim()),
                                "command" => {
                                    if let Ok(arr) = serde_json::from_str::<Vec<String>>(v.trim()) {
                                        t.command = arr;
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
                _ => {}
            }
        }
    }
    if let Some(t) = cur_tool.take() {
        meta.tools.push(t);
    }
    if meta.name.is_empty() {
        return Err("SKILL.md frontmatter missing name".into());
    }
    Ok((meta, body.trim().to_string()))
}

fn unquote(s: &str) -> String {
    let s = s.trim();
    if (s.starts_with('"') && s.ends_with('"')) || (s.starts_with('\'') && s.ends_with('\'')) {
        if s.len() >= 2 {
            return s[1..s.len() - 1].to_string();
        }
    }
    s.to_string()
}

/// Minimal FIPS 180-4 SHA-256 hex digest (zero external crates).
fn sha256_hex(data: &[u8]) -> String {
    const K: [u32; 64] = [
        0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4,
        0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3, 0x72be5d74, 0x80deb1fe,
        0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f,
        0x4a7484aa, 0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7,
        0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc,
        0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
        0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116,
        0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f, 0x682e6ff3,
        0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7,
        0xc67178f2,
    ];
    let mut h: [u32; 8] = [
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab,
        0x5be0cd19,
    ];

    let bit_len = (data.len() as u64).wrapping_mul(8);
    let mut msg = Vec::with_capacity(((data.len() + 9 + 63) / 64) * 64);
    msg.extend_from_slice(data);
    msg.push(0x80);
    while (msg.len() % 64) != 56 {
        msg.push(0);
    }
    msg.extend_from_slice(&bit_len.to_be_bytes());

    for chunk in msg.chunks_exact(64) {
        let mut w = [0u32; 64];
        for i in 0..16 {
            w[i] = u32::from_be_bytes([
                chunk[4 * i],
                chunk[4 * i + 1],
                chunk[4 * i + 2],
                chunk[4 * i + 3],
            ]);
        }
        for i in 16..64 {
            let s0 = w[i - 15].rotate_right(7) ^ w[i - 15].rotate_right(18) ^ (w[i - 15] >> 3);
            let s1 = w[i - 2].rotate_right(17) ^ w[i - 2].rotate_right(19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16]
                .wrapping_add(s0)
                .wrapping_add(w[i - 7])
                .wrapping_add(s1);
        }
        let [mut a, mut b, mut c, mut d, mut e, mut f, mut g, mut hh] = h;
        for i in 0..64 {
            let s1 = e.rotate_right(6) ^ e.rotate_right(11) ^ e.rotate_right(25);
            let ch = (e & f) ^ ((!e) & g);
            let t1 = hh
                .wrapping_add(s1)
                .wrapping_add(ch)
                .wrapping_add(K[i])
                .wrapping_add(w[i]);
            let s0 = a.rotate_right(2) ^ a.rotate_right(13) ^ a.rotate_right(22);
            let maj = (a & b) ^ (a & c) ^ (b & c);
            let t2 = s0.wrapping_add(maj);

            hh = g;
            g = f;
            f = e;
            e = d.wrapping_add(t1);
            d = c;
            c = b;
            b = a;
            a = t1.wrapping_add(t2);
        }
        h[0] = h[0].wrapping_add(a);
        h[1] = h[1].wrapping_add(b);
        h[2] = h[2].wrapping_add(c);
        h[3] = h[3].wrapping_add(d);
        h[4] = h[4].wrapping_add(e);
        h[5] = h[5].wrapping_add(f);
        h[6] = h[6].wrapping_add(g);
        h[7] = h[7].wrapping_add(hh);
    }

    let mut hex = String::with_capacity(64);
    for word in h {
        use std::fmt::Write;
        let _ = write!(&mut hex, "{word:08x}");
    }
    hex
}

#[cfg(test)]
mod tests {
    use super::*;

    fn full_x2_caps() -> Value {
        json!({
            "arm_joints": (0..14).map(|i| format!("j{i}")).collect::<Vec<_>>(),
            "vision_streams": [{ "id": "rgbd_rgb" }],
            "speed_bounds": { "forward": { "min": -0.4, "max": 0.4 } }
        })
    }

    #[test]
    fn sha256_matches_standard_vector() {
        assert_eq!(
            sha256_hex(b"abc"),
            "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"
        );
    }

    #[test]
    fn loads_workspace_skills_and_references() {
        let root = Path::new(env!("CARGO_MANIFEST_DIR"))
            .join("../..")
            .join("skills");
        let reg = SkillRegistry::load_from_dir(&root, &full_x2_caps()).expect("load skills");
        let summary = reg.loaded_summary();
        let names: Vec<&str> = summary
            .iter()
            .filter_map(|v| v["name"].as_str())
            .collect();

        for expected in [
            "x2-supermarket-fetch",
            "x2-ik-manipulation",
            "x2-locomotion",
            "evidence-driven-gripper",
            "tool-selection",
            "grasp-geometry",
            "reachability-and-recovery",
            "state-verification",
            "placement-and-engagement",
            "motion-recovery",
            "return-to-start",
            "lingxi-x2-reference",
        ] {
            assert!(
                names.contains(&expected),
                "missing skill {expected}, loaded={names:?}"
            );
        }
        assert!(
            summary.iter().all(|v| v["active"].as_bool() == Some(true)),
            "all skills should be active under full x2 capabilities: {summary:?}"
        );

        let listed = reg.list_skills_json();
        let paths: Vec<&str> = listed["skills"]
            .as_array()
            .unwrap()
            .iter()
            .filter_map(|v| v["path"].as_str())
            .collect();
        for rel in [
            "index.md",
            "evidence-driven-gripper/SKILL.md",
            "tool-selection/references/rgb-grounding.md",
            "tool-selection/references/depth-grounding.md",
            "grasp-geometry/references/shape-based-grasping.md",
            "grasp-geometry/references/contact-calculation.md",
            "lingxi-x2-reference/references/robot-reference.md",
            "lingxi-x2-reference/references/perception-reference.md",
            "lingxi-x2-reference/references/motion-control.md",
        ] {
            assert!(paths.contains(&rel), "missing doc {rel}, listed={paths:?}");
        }

        // Read by exact path and by shorthand skill name
        let doc = reg
            .read_skill_json("grasp-geometry/references/shape-based-grasping.md")
            .expect("read reference");
        assert_eq!(doc["ok"], true);
        assert!(doc["content"].as_str().unwrap().contains("局部几何形态"));
        assert_eq!(doc["sha256"].as_str().unwrap().len(), 64);

        let shorthand = reg.read_skill_json("motion-recovery").expect("shorthand");
        assert_eq!(shorthand["path"], "motion-recovery/SKILL.md");

        // Reject path traversal
        assert!(reg.read_skill_json("../Cargo.toml").is_err());
        assert!(reg.read_skill_json("/etc/passwd").is_err());

        // Compact routing prompt includes index & references
        let idx = reg.skill_index_prompt();
        assert!(idx.contains("evidence-driven-gripper/SKILL.md"));
        assert!(idx.contains("tool-selection/references/rgb-grounding.md"));
    }
}
