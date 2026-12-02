use serde::{Deserialize, Serialize};
use std::collections::HashSet;
use std::fs;
use std::path::{Path, PathBuf};

pub const FOURCC_MJPG: u32 = u32::from_le_bytes(*b"MJPG");
pub const FOURCC_YUYV: u32 = u32::from_le_bytes(*b"YUYV");

pub const V4L2_CTRL_TYPE_INTEGER: u32 = 1;
pub const V4L2_CTRL_TYPE_BOOLEAN: u32 = 2;
pub const V4L2_CTRL_TYPE_MENU: u32 = 3;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NativeMode {
    pub width: u32,
    pub height: u32,
    pub fps: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ModeSpec {
    pub width: u32,
    pub height: u32,
    pub fps: Vec<u32>,
    #[serde(default)]
    pub yuyv_fps: Option<Vec<u32>>,
    pub formats: Vec<String>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MenuItemSpec {
    pub index: u32,
    pub label: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ControlSpec {
    pub key: String,
    pub cid: u32,
    pub name: String,
    #[serde(rename = "type")]
    pub ctrl_type: String,
    pub min: i32,
    pub max: i32,
    pub step: i32,
    pub default: i32,
    #[serde(default)]
    pub menu_items: Vec<MenuItemSpec>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct SensorSpec {
    pub dsnu_sigma: f32,
    pub prnu_sigma: f32,
    pub col_fpn_sigma: f32,
    pub iso_base: f32,
    pub iso_max: f32,
    pub luma_ref: f32,
    pub shot_noise_k: f32,
    pub read_noise_k: f32,
    pub black_pedestal: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct OpticsSpec {
    pub barrel_k1: f32,
    pub barrel_k2: f32,
    pub vignette_strength: f32,
    pub vignette_fourth: f32,
    pub lca_red: f32,
    pub lca_blue: f32,
    pub corner_softness: f32,
    pub overscan_margin: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct TemporalSpec {
    pub rolling_shutter_readout: f32,
    pub rolling_shutter_gain: f32,
    pub jitter_sigma: f32,
    pub jitter_stiffness: f32,
    pub jitter_damping: f32,
    pub ae_target_luma: f32,
    pub ae_overshoot: f32,
    pub af_optimal_focus: i32,
    pub af_hunt_amplitude: f32,
    pub awb_ref_temp_k: f32,
    pub scene_change_luma_thresh: f32,
    pub scene_change_chroma_thresh: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct PacerSpec {
    pub jitter_fraction: f32,
    pub drop_probability: f32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EncoderSpec {
    pub mjpeg_quality: u8,
    pub keyframe_interval_min: u32,
    pub keyframe_interval_max: u32,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct DeviceProfile {
    pub id: String,
    pub display_name: String,
    pub vendor: String,
    pub model: String,
    pub vid: String,
    pub pid: String,
    #[serde(default)]
    pub bcd_device: Option<String>,
    #[serde(default)]
    pub audio_channels: Option<u32>,
    pub bus_info: String,
    pub sensor_seed: u64,
    pub native_mode: NativeMode,
    pub default_format: String,
    pub modes: Vec<ModeSpec>,
    pub controls: Vec<ControlSpec>,
    pub sensor: SensorSpec,
    pub optics: OpticsSpec,
    pub temporal: TemporalSpec,
    pub pacer: PacerSpec,
    pub encoder: EncoderSpec,
}

impl DeviceProfile {
    pub fn resolve_path(root: &Path, spec: &str) -> Result<PathBuf, String> {
        let direct = PathBuf::from(spec);
        if direct.is_file() {
            return Ok(direct);
        }
        let in_profiles = root.join("profiles").join(spec);
        if in_profiles.is_file() {
            return Ok(in_profiles);
        }
        let with_ext = root.join("profiles").join(format!("{spec}.json"));
        if with_ext.is_file() {
            return Ok(with_ext);
        }
        Err(format!(
            "profile '{}' not found (checked direct path and {}/profiles/{}.json)",
            spec,
            root.display(),
            spec
        ))
    }

    pub fn load(path: &Path) -> Result<Self, String> {
        let raw = fs::read_to_string(path)
            .map_err(|e| format!("failed to read profile {}: {e}", path.display()))?;
        let profile: Self = serde_json::from_str(&raw)
            .map_err(|e| format!("failed to parse profile {}: {e}", path.display()))?;
        profile.validate()?;
        Ok(profile)
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.id.is_empty() {
            return Err("profile id must not be empty".into());
        }
        if self.display_name.is_empty() || self.display_name.len() > 31 {
            return Err("display_name must be 1..=31 bytes".into());
        }
        if self.vid.len() != 4 || u16::from_str_radix(&self.vid, 16).is_err() {
            return Err(format!("invalid vid '{}': expected 4 hex chars", self.vid));
        }
        if self.pid.len() != 4 || u16::from_str_radix(&self.pid, 16).is_err() {
            return Err(format!("invalid pid '{}': expected 4 hex chars", self.pid));
        }
        if self.modes.is_empty() {
            return Err("modes table must not be empty".into());
        }
        for m in &self.modes {
            if m.width < 160 || m.height < 120 || m.width % 2 != 0 || m.height % 2 != 0 {
                return Err(format!("invalid mode dimensions {}x{}", m.width, m.height));
            }
            if m.fps.is_empty() || m.fps.iter().any(|&f| f == 0 || f > 120) {
                return Err(format!("invalid fps list in mode {}x{}", m.width, m.height));
            }
            if let Some(ref yf) = m.yuyv_fps {
                if yf.is_empty() || yf.iter().any(|&f| f == 0 || f > 120) {
                    return Err(format!("invalid yuyv_fps list in mode {}x{}", m.width, m.height));
                }
            }
            if m.formats.is_empty() {
                return Err(format!("empty formats in mode {}x{}", m.width, m.height));
            }
            for fmt in &m.formats {
                if fmt != "MJPG" && fmt != "YUYV" {
                    return Err(format!("unsupported pixel format '{fmt}'"));
                }
            }
        }
        let mut seen_cids = HashSet::new();
        let mut seen_keys = HashSet::new();
        for c in &self.controls {
            if !seen_cids.insert(c.cid) {
                return Err(format!("duplicate control cid 0x{:08x}", c.cid));
            }
            if !seen_keys.insert(c.key.as_str()) {
                return Err(format!("duplicate control key '{}'", c.key));
            }
            if c.name.is_empty() || c.name.len() > 31 {
                return Err(format!("control '{}' name must be 1..=31 bytes", c.key));
            }
            if c.min > c.max || c.default < c.min || c.default > c.max {
                return Err(format!("control '{}' has invalid range/default", c.key));
            }
            if c.step < 1 {
                return Err(format!("control '{}' step must be >= 1", c.key));
            }
            match c.ctrl_type.as_str() {
                "integer" | "boolean" => {}
                "menu" => {
                    if c.menu_items.is_empty() {
                        return Err(format!("menu control '{}' has no menu_items", c.key));
                    }
                    if !c.menu_items.iter().any(|it| it.index as i32 == c.default) {
                        return Err(format!(
                            "menu control '{}' default {} not in menu_items",
                            c.key, c.default
                        ));
                    }
                }
                other => return Err(format!("unsupported control type '{other}'")),
            }
        }
        if !(0.0..=0.15).contains(&self.pacer.jitter_fraction) {
            return Err("pacer.jitter_fraction out of [0.0, 0.15]".into());
        }
        if !(0.0..=0.2).contains(&self.pacer.drop_probability) {
            return Err("pacer.drop_probability out of [0.0, 0.2]".into());
        }
        if self.encoder.keyframe_interval_min == 0
            || self.encoder.keyframe_interval_min > self.encoder.keyframe_interval_max
        {
            return Err("invalid encoder keyframe interval range".into());
        }
        Ok(())
    }

    pub fn default_fourcc(&self) -> u32 {
        match self.default_format.as_str() {
            "YUYV" => FOURCC_YUYV,
            _ => FOURCC_MJPG,
        }
    }

    pub fn serial_hex(&self) -> String {
        format!("{:016X}", self.sensor_seed)
    }

    pub fn control_by_key(&self, key: &str) -> Option<&ControlSpec> {
        self.controls.iter().find(|c| c.key == key)
    }
}

pub fn fourcc_str(fourcc: u32) -> String {
    let b = fourcc.to_le_bytes();
    String::from_utf8_lossy(&b).into_owned()
}

pub fn str_to_fourcc(s: &str) -> Option<u32> {
    match s {
        "MJPG" | "MJPEG" => Some(FOURCC_MJPG),
        "YUYV" | "YUY2" => Some(FOURCC_YUYV),
        _ => None,
    }
}

pub fn ctrl_type_to_v4l2(t: &str) -> u32 {
    match t {
        "boolean" => V4L2_CTRL_TYPE_BOOLEAN,
        "menu" => V4L2_CTRL_TYPE_MENU,
        _ => V4L2_CTRL_TYPE_INTEGER,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_and_validates_bundled_profiles() {
        let root = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
        for name in ["c505e_hd_webcam", "logitech_c920", "chicony_integrated_720p"] {
            let path = DeviceProfile::resolve_path(&root, name).expect("resolve profile");
            let prof = DeviceProfile::load(&path).expect("load profile");
            assert_eq!(prof.id, name);
            assert!(!prof.modes.is_empty());
            assert!(!prof.controls.is_empty());
        }
    }
}
