// SPDX-License-Identifier: GPL-2.0-only
// Zero-dependency pure-Rust PKZIP (STORE + IEEE CRC-32) diagnostic bundle exporter.
// Packages sanitized hardware recon, votable status, active config/state, logs, recent valid CSVs,
// and whitelist-filtered charging kernel dmesg lines into a single `.zip` for issue reporting.

use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

use crate::device::{run_recon, DevicePolicy};
use crate::sys::{
    epoch_secs, find_cmd, format_compact_ts, local_tz_offset_secs, unix_to_civil_with_offset,
    SysEnv, MODULE_VERSION,
};
use crate::webui::{
    cmd_nodes, cmd_status, count_csv_rows, list_csv_files_sorted, load_csv_row_cache,
    validate_csv_name,
};

const MAX_LOG_BYTES: usize = 512 * 1024;
const MAX_RECENT_CSVS: usize = 3;
const MAX_DMESG_LINES: usize = 400;

/// Standard IEEE 802.3 CRC-32 (`0xEDB88320` reflected polynomial).
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc = 0xffff_ffffu32;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xedb8_8320u32 & mask);
        }
    }
    !crc
}

fn dos_datetime_from_unix(epoch: u64, tz_off: i64) -> (u16, u16) {
    let (y, mo, d, h, mi, s) = unix_to_civil_with_offset(epoch, tz_off);
    let dos_year = (y.clamp(1980, 2107) - 1980) as u16;
    let dos_date = (dos_year << 9) | ((mo as u16) << 5) | (d as u16);
    let dos_time = ((h as u16) << 11) | ((mi as u16) << 5) | ((s as u16) / 2);
    (dos_time, dos_date)
}

struct ZipEntryMeta {
    name: Vec<u8>,
    crc32: u32,
    size: u32,
    offset: u32,
    dos_time: u16,
    dos_date: u16,
}

/// Minimal pure-Rust PKZIP writer (method 0 = STORE, UTF-8 names, standard CRC-32).
pub struct ZipWriter {
    buf: Vec<u8>,
    entries: Vec<ZipEntryMeta>,
    dos_time: u16,
    dos_date: u16,
}

impl ZipWriter {
    pub fn new(epoch: u64, tz_off: i64) -> Self {
        let (dos_time, dos_date) = dos_datetime_from_unix(epoch, tz_off);
        Self {
            buf: Vec::with_capacity(64 * 1024),
            entries: Vec::new(),
            dos_time,
            dos_date,
        }
    }

    pub fn add_file(&mut self, name: &str, data: &[u8]) -> Result<(), &'static str> {
        let name_bytes = name.as_bytes();
        if name_bytes.len() > u16::MAX as usize || data.len() > u32::MAX as usize {
            return Err("entry_too_large");
        }
        let offset = u32::try_from(self.buf.len()).map_err(|_| "archive_too_large")?;
        let crc = crc32_ieee(data);
        let size = data.len() as u32;

        // Local file header (30 bytes + filename + payload)
        self.buf.extend_from_slice(&0x0403_4b50u32.to_le_bytes());
        self.buf.extend_from_slice(&20u16.to_le_bytes()); // version needed: 2.0
        self.buf.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 filename flag
        self.buf.extend_from_slice(&0u16.to_le_bytes()); // method 0 = STORE
        self.buf.extend_from_slice(&self.dos_time.to_le_bytes());
        self.buf.extend_from_slice(&self.dos_date.to_le_bytes());
        self.buf.extend_from_slice(&crc.to_le_bytes());
        self.buf.extend_from_slice(&size.to_le_bytes());
        self.buf.extend_from_slice(&size.to_le_bytes());
        self.buf.extend_from_slice(&(name_bytes.len() as u16).to_le_bytes());
        self.buf.extend_from_slice(&0u16.to_le_bytes()); // extra len
        self.buf.extend_from_slice(name_bytes);
        self.buf.extend_from_slice(data);

        self.entries.push(ZipEntryMeta {
            name: name_bytes.to_vec(),
            crc32: crc,
            size,
            offset,
            dos_time: self.dos_time,
            dos_date: self.dos_date,
        });
        Ok(())
    }

    pub fn finish(mut self) -> Result<Vec<u8>, &'static str> {
        let cd_offset = u32::try_from(self.buf.len()).map_err(|_| "archive_too_large")?;
        for e in &self.entries {
            // Central directory file header (46 bytes + filename)
            self.buf.extend_from_slice(&0x0201_4b50u32.to_le_bytes());
            self.buf.extend_from_slice(&0x0314u16.to_le_bytes()); // Unix + v2.0
            self.buf.extend_from_slice(&20u16.to_le_bytes()); // version needed: 2.0
            self.buf.extend_from_slice(&0x0800u16.to_le_bytes()); // UTF-8 flag
            self.buf.extend_from_slice(&0u16.to_le_bytes()); // method 0 = STORE
            self.buf.extend_from_slice(&e.dos_time.to_le_bytes());
            self.buf.extend_from_slice(&e.dos_date.to_le_bytes());
            self.buf.extend_from_slice(&e.crc32.to_le_bytes());
            self.buf.extend_from_slice(&e.size.to_le_bytes());
            self.buf.extend_from_slice(&e.size.to_le_bytes());
            self.buf.extend_from_slice(&(e.name.len() as u16).to_le_bytes());
            self.buf.extend_from_slice(&0u16.to_le_bytes()); // extra len
            self.buf.extend_from_slice(&0u16.to_le_bytes()); // comment len
            self.buf.extend_from_slice(&0u16.to_le_bytes()); // disk start
            self.buf.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
            self.buf.extend_from_slice(&(0o100644u32 << 16).to_le_bytes()); // external attrs (-rw-r--r--)
            self.buf.extend_from_slice(&e.offset.to_le_bytes());
            self.buf.extend_from_slice(&e.name);
        }
        let cd_size = u32::try_from(self.buf.len())
            .map_err(|_| "archive_too_large")?
            .saturating_sub(cd_offset);
        let count = u16::try_from(self.entries.len()).map_err(|_| "too_many_entries")?;

        // End of central directory record (22 bytes)
        self.buf.extend_from_slice(&0x0605_4b50u32.to_le_bytes());
        self.buf.extend_from_slice(&0u16.to_le_bytes()); // disk number
        self.buf.extend_from_slice(&0u16.to_le_bytes()); // cd start disk
        self.buf.extend_from_slice(&count.to_le_bytes());
        self.buf.extend_from_slice(&count.to_le_bytes());
        self.buf.extend_from_slice(&cd_size.to_le_bytes());
        self.buf.extend_from_slice(&cd_offset.to_le_bytes());
        self.buf.extend_from_slice(&0u16.to_le_bytes()); // comment len
        Ok(self.buf)
    }
}

/// Strict charging-driver whitelist filter for kernel `dmesg` output.
/// Only keeps lines belonging to Oplus/cvchg charging subsystems and excludes boot command-line lines.
pub fn filter_dmesg_charging_lines(raw: &str, max_lines: usize) -> (String, usize) {
    const KEYWORDS: &[&str] = &[
        "oplus_chg",
        "oplus_ufcs",
        "oplus_pps",
        "oplus_vooc",
        "oplus_cpa",
        "oplus_gauge",
        "cpa_power",
        "cvchg",
        "battery_charger",
        "wired_online",
        "chg_type",
        "pmic_glink",
        "oplus-votable",
        "votable",
    ];
    let mut matched: Vec<&str> = Vec::new();
    for line in raw.lines() {
        let low = line.to_ascii_lowercase();
        if low.contains("command line:") || low.contains("serialno=") || low.contains("androidboot.")
        {
            continue;
        }
        if KEYWORDS.iter().any(|kw| low.contains(kw)) {
            matched.push(line);
        }
    }
    let start = matched.len().saturating_sub(max_lines);
    let kept = &matched[start..];
    if kept.is_empty() {
        return (String::new(), 0);
    }
    let mut out = String::with_capacity(kept.len() * 96);
    for l in kept {
        out.push_str(l);
        out.push('\n');
    }
    (out, kept.len())
}

fn read_dmesg_charging(max_lines: usize) -> (String, usize) {
    let dmesg_cmd = find_cmd("dmesg");
    let Ok(out) = Command::new(&dmesg_cmd).output() else {
        return (String::new(), 0);
    };
    if !out.status.success() {
        return (String::new(), 0);
    }
    let raw = String::from_utf8_lossy(&out.stdout);
    filter_dmesg_charging_lines(&raw, max_lines)
}

fn read_tail_capped(path: &Path, max_bytes: usize) -> Option<Vec<u8>> {
    let data = fs::read(path).ok()?;
    if data.len() <= max_bytes {
        return Some(data);
    }
    let mut start = data.len() - max_bytes;
    if let Some(nl) = data[start..].iter().position(|&b| b == b'\n') {
        start += nl + 1;
    }
    let mut out = b"[... truncated older log lines ...]\n".to_vec();
    out.extend_from_slice(&data[start..]);
    Some(out)
}

fn sanitize_model_tag(model: &str) -> String {
    let clean: String = model
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || *c == '-' || *c == '_')
        .take(24)
        .collect();
    if clean.is_empty() {
        "UNKNOWN".to_string()
    } else {
        clean
    }
}

fn pick_non_empty_csvs(env: &SysEnv, selected_csv: Option<&str>) -> Vec<(String, PathBuf)> {
    let all = list_csv_files_sorted(&env.log_dir, false);
    let (cache, _) = load_csv_row_cache(&env.csv_cache_file());
    let mut picked: Vec<(String, PathBuf)> = Vec::new();

    // Prioritize explicitly selected CSV if valid and present
    if let Some(sel) = selected_csv.filter(|s| validate_csv_name(s)) {
        let p = env.log_dir.join(sel);
        if p.is_file() {
            picked.push((sel.to_string(), p));
        }
    }

    for (bn, path, sz, mt) in all {
        if picked.len() >= MAX_RECENT_CSVS + usize::from(selected_csv.is_some()) {
            break;
        }
        if picked.iter().any(|(n, _)| n == &bn) {
            continue;
        }
        let rows = if bn.ends_with(".csv.gz") {
            cache
                .get(&bn)
                .filter(|&&(c_sz, c_mt, _)| c_sz == sz && c_mt == mt)
                .map(|&(_, _, r)| r)
                .unwrap_or_else(|| count_csv_rows(&path))
        } else {
            count_csv_rows(&path)
        };
        if rows > 1 {
            picked.push((bn, path));
        }
        if picked.len() >= MAX_RECENT_CSVS && selected_csv.is_none() {
            break;
        }
    }
    picked
}

#[derive(Clone, Debug)]
pub struct BundleReport {
    pub path: PathBuf,
    pub bytes: usize,
    pub files: usize,
    pub csv_count: usize,
    pub dmesg_lines: usize,
}

/// Build and atomically write a sanitized `.zip` diagnostic bundle into `env.export_dir`.
pub fn export_diag_bundle(
    env: &SysEnv,
    selected_csv: Option<&str>,
    include_dmesg: bool,
) -> Result<BundleReport, &'static str> {
    fs::create_dir_all(&env.export_dir).map_err(|_| "mkdir_failed")?;

    let policy = DevicePolicy::resolve(env, 0);
    let status_txt = cmd_status(env);
    let recon_txt = run_recon(env);
    let nodes_txt = cmd_nodes(env);

    let mut payload: Vec<(String, Vec<u8>)> = Vec::new();
    payload.push(("recon.txt".to_string(), recon_txt.into_bytes()));
    payload.push(("nodes.txt".to_string(), nodes_txt.into_bytes()));

    if let Ok(conf) = fs::read(&env.conf_path) {
        payload.push(("cvchg.conf".to_string(), conf));
    }
    if let Ok(st) = fs::read(env.state_file()) {
        payload.push(("state.txt".to_string(), st));
    }
    if let Ok(th) = fs::read(env.thermal_file()) {
        payload.push(("thermal.txt".to_string(), th));
    }
    if let Some(log0) = read_tail_capped(&env.log_file(), MAX_LOG_BYTES) {
        payload.push(("logs/cvchg.log".to_string(), log0));
    }
    let log1_path = env.log_dir.join("cvchg.log.1");
    if let Some(log1) = read_tail_capped(&log1_path, MAX_LOG_BYTES) {
        payload.push(("logs/cvchg.log.1".to_string(), log1));
    }

    let csvs = pick_non_empty_csvs(env, selected_csv);
    let mut csv_count = 0usize;
    for (bn, path) in csvs {
        if let Ok(bytes) = fs::read(&path) {
            payload.push((format!("csv/{}", bn), bytes));
            csv_count += 1;
        }
    }

    let mut dmesg_lines = 0usize;
    if include_dmesg {
        let (dm_txt, n) = read_dmesg_charging(MAX_DMESG_LINES);
        if n > 0 {
            dmesg_lines = n;
            payload.push(("dmesg_chg.txt".to_string(), dm_txt.into_bytes()));
        }
    }

    let ts_tag = format_compact_ts();
    let model_tag = sanitize_model_tag(&policy.model);
    let mut manifest = String::with_capacity(4096);
    manifest.push_str("# cvchg diagnostic bundle (sanitized — safe to attach to GitHub issue)\n\n");
    manifest.push_str("[BUNDLE]\n");
    manifest.push_str(&format!("module_version={}\n", MODULE_VERSION));
    manifest.push_str(&format!("exported_at={}\n", ts_tag));
    manifest.push_str(&format!("model={}\n", policy.model));
    manifest.push_str(&format!("cell_series={}\n", policy.cell_series.as_str()));
    manifest.push_str(&format!("soc_vendor={}\n", policy.soc_vendor.as_str()));
    manifest.push_str(&format!("kmi_key={}\n", policy.kmi_key));
    manifest.push_str(&format!("profile={}\n", policy.profile_label));
    manifest.push_str(&format!("csv_count={}\n", csv_count));
    manifest.push_str(&format!("dmesg_lines={}\n\n", dmesg_lines));
    manifest.push_str("[FILES]\n");
    for (name, bytes) in &payload {
        manifest.push_str(&format!("{} ({} B)\n", name, bytes.len()));
    }
    manifest.push_str("\n[LIVE_STATUS]\n");
    manifest.push_str(&status_txt);

    let mut zip = ZipWriter::new(epoch_secs(), local_tz_offset_secs());
    zip.add_file("manifest.txt", manifest.as_bytes())?;
    for (name, bytes) in &payload {
        zip.add_file(name, bytes)?;
    }
    let files = 1 + payload.len();
    let archive = zip.finish()?;

    let out_name = format!("cvchg-diag-{}-{}.zip", model_tag, ts_tag);
    let out_path = env.export_dir.join(&out_name);
    let tmp_path = env.export_dir.join(format!(".{}.tmp.{}", out_name, std::process::id()));
    let write_res = (|| -> std::io::Result<()> {
        let mut f = File::create(&tmp_path)?;
        f.write_all(&archive)?;
        f.sync_all()?;
        Ok(())
    })();
    if write_res.is_err() {
        let _ = fs::remove_file(&tmp_path);
        return Err("write_failed");
    }
    if fs::rename(&tmp_path, &out_path).is_err() {
        let _ = fs::remove_file(&tmp_path);
        return Err("rename_failed");
    }

    Ok(BundleReport {
        path: out_path,
        bytes: archive.len(),
        files,
        csv_count,
        dmesg_lines,
    })
}
