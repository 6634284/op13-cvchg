// SPDX-License-Identifier: GPL-2.0-only
// cvchg — OnePlus 13 (PJZ110) multi-protocol constant-voltage charging controller (Rust).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

mod config;
mod control;
mod netlink;
mod power;
mod service;
mod sys;
mod webui;

use std::process::ExitCode;

use crate::control::run_controller;
use crate::netlink::wait_for_charger;
use crate::service::{run_post_fs_data, run_service, run_service_daemon, run_uninstall};
use crate::sys::{SysEnv, MODULE_VERSION};
use crate::webui::dispatch_webui;

fn usage_text() -> String {
    format!(
        "cvchg {} — OnePlus 13 (PJZ110) multi-protocol constant-voltage charging controller\n\
         Usage:\n  \
           cvchg run              Run constant-voltage & thermal controller\n  \
           cvchg wait [0|1]       Zero-polling netlink USB plug listener (default 1)\n  \
           cvchg service          Boot daemon (insmod + wait + run + failsafe guard)\n  \
           cvchg service-daemon   Spawn detached background service daemon (reparented)\n  \
           cvchg post-fs-data     Early boot stale state cleanup\n  \
           cvchg uninstall        Stop service, restore nodes/hooks, rmmod\n  \
           cvchg webui <cmd> ...  WebUI backend CLI (status/nodes/diag/set_conf/...)\n  \
           cvchg --version        Print version\n  \
           cvchg --help           Show this help\n",
        MODULE_VERSION
    )
}

fn main() -> ExitCode {
    let args: Vec<String> = std::env::args().collect();
    let sub = args.get(1).map(|s| s.as_str()).unwrap_or("");
    let env = SysEnv::from_env();

    let rc = match sub {
        "run" => run_controller(env),
        "wait" => {
            let target = args.get(2).map(|s| s.as_str()) != Some("0");
            wait_for_charger(&env.usb_online_file, target)
        }
        "service" => run_service(env),
        "service-daemon" => run_service_daemon(env),
        "post-fs-data" => run_post_fs_data(env),
        "uninstall" => run_uninstall(env),
        "webui" => {
            let (code, output) = dispatch_webui(&env, &args[2..]);
            print!("{}", output);
            code
        }
        "--version" | "-V" | "version" => {
            println!("cvchg {} (Rust / OnePlus 13 PJZ110)", MODULE_VERSION);
            0
        }
        "--help" | "-h" | "help" => {
            print!("{}", usage_text());
            0
        }
        _ => {
            eprint!("{}", usage_text());
            2
        }
    };

    ExitCode::from((rc & 0xff) as u8)
}

#[cfg(test)]
mod tests {
    use crate::config::{conf_update_keys, conf_write_default, Config};
    use crate::control::{
        compute_eff_thresholds, compute_eff_thresholds_with_ladder, compute_pps_envelope,
        file_meta_sig, GaugeTracker, PidState, ThermalState, PPS_SAFE_CLAMP_NO_LADDER_MV,
    };
    use crate::netlink::uevent_is_power_supply;
    use crate::power::{cap_for_proto_with_imax, cap_from_power};
    use crate::service::{ko_guard_signature, should_skip_insmod};
    use crate::sys::{
        classify_module_argv, clear_all_forces, find_shell_back_tz, has_other_service_in_tree,
        is_valid_cell_vbat_mv, normalize_dir, parse_tz_offset_hhmm, plc_bypass_status,
        read_battery_log, set_disable_node, unix_to_civil_with_offset, SysEnv, VOT_NODES,
    };
    use crate::webui::{dispatch_webui, validate_csv_name};
    use std::collections::HashMap;
    use std::fs;
    use std::os::unix::fs::PermissionsExt;
    use std::path::PathBuf;

    fn make_temp_env(name: &str) -> (PathBuf, SysEnv) {
        let base = std::env::temp_dir().join(format!(
            "cvchg_op13_test_{}_{}",
            name,
            std::process::id()
        ));
        let _ = fs::remove_dir_all(&base);
        let mod_dir = base.join("mod");
        let log_dir = mod_dir.join("logs");
        let vot_dir = base.join("vot");
        let batt_dir = base.join("batt");
        let common_dir = base.join("common");
        let param_dir = base.join("params");
        let thermal_dir = base.join("thermal");
        let export_dir = base.join("export");
        fs::create_dir_all(&log_dir).unwrap();
        fs::create_dir_all(&batt_dir).unwrap();
        fs::create_dir_all(&common_dir).unwrap();
        fs::create_dir_all(&param_dir).unwrap();
        fs::create_dir_all(thermal_dir.join("thermal_zone42")).unwrap();
        fs::create_dir_all(&export_dir).unwrap();

        for &v in VOT_NODES
            .iter()
            .chain(["PLC_FORCE_BUCK", "WIRED_CHARGING_DISABLE"].iter())
        {
            let vd = vot_dir.join(v);
            fs::create_dir_all(&vd).unwrap();
            fs::write(vd.join("force_active"), "0\n").unwrap();
            fs::write(vd.join("force_val"), "0\n").unwrap();
            fs::write(vd.join("status"), format!("{}: effective=0\n", v)).unwrap();
        }
        fs::write(
            vot_dir.join("UFCS_CURR/status"),
            "UFCS_CURR: ADAPTER_IMAX_VOTER: en=1, v=9100\nUFCS_CURR: effective=9100\n",
        )
        .unwrap();
        fs::write(batt_dir.join("mmi_charging_enable"), "1\n").unwrap();
        fs::write(
            batt_dir.join("battery_log_head"),
            ",batt_temp,shell_temp,vbat_mv,vbat_min_mv,ibat_ma,batt_soc,ui_soc,wired_online,charge_type,notify_code,wired_ibus_ma,wired_vbus_mv,smooth_soc,led_on,fv_mv,fcc_ma,wired_icl_ma,mmi_chg,batt_soh,batt_rm,batt_fcc\n",
        )
        .unwrap();
        fs::write(
            batt_dir.join("battery_log_content"),
            ",385,372,4420,4418,-6800,62,64,1,15,0,3400,10800,64,1,4560,6000,3000,1,98,3800,5900\n",
        )
        .unwrap();
        fs::write(common_dir.join("adapter_power"), "100000\n").unwrap();
        fs::write(common_dir.join("cpa_power"), "100000\n").unwrap();
        fs::write(common_dir.join("plc"), "status=2\n").unwrap();
        fs::write(common_dir.join("usb_online"), "1\n").unwrap();
        fs::write(thermal_dir.join("thermal_zone42/type"), "shell_back\n").unwrap();
        fs::write(thermal_dir.join("thermal_zone42/emul_temp"), "0\n").unwrap();
        fs::write(thermal_dir.join("thermal_zone42/temp"), "37200\n").unwrap();
        fs::write(base.join("modules"), "cvchg 45056 0 - Live 0x0\n").unwrap();
        fs::write(param_dir.join("full_hook"), "N\n").unwrap();
        fs::write(param_dir.join("ladder_hook"), "N\n").unwrap();
        fs::write(param_dir.join("warm_hook"), "0\n").unwrap();
        fs::write(param_dir.join("pdo_hook"), "N\n").unwrap();
        fs::write(param_dir.join("puc_stat"), "10 2 1 0 1 888 0 0\n").unwrap();
        fs::write(param_dir.join("full_stat"), "50 3 1\n").unwrap();
        fs::write(param_dir.join("warm_stat"), "1 1 1 440 1 0 0 0 20 2 0\n").unwrap();
        fs::write(param_dir.join("pdo_stat"), "1 456 24 0 10880 1 0 0 0\n").unwrap();
        fs::write(
            mod_dir.join("module.prop"),
            "id=cvchg\nversion=v2.0.0\nversionCode=100\n",
        )
        .unwrap();

        let env = SysEnv {
            conf_path: mod_dir.join("cvchg.conf"),
            mod_dir,
            log_dir,
            vot_dir,
            batt_dir: batt_dir.clone(),
            adp_file: common_dir.join("adapter_power"),
            cpa_file: common_dir.join("cpa_power"),
            mmi_file: batt_dir.join("mmi_charging_enable"),
            head_file: batt_dir.join("battery_log_head"),
            content_file: batt_dir.join("battery_log_content"),
            cvchg_param_dir: param_dir,
            usb_online_file: common_dir.join("usb_online"),
            plc_file: common_dir.join("plc"),
            thermal_root: thermal_dir,
            proc_modules: base.join("modules"),
            export_dir,
            dry_run: false,
        };
        assert!(conf_write_default(&env, false));
        (base, env)
    }

    #[test]
    fn test_local_timezone_parser_and_civil_conversion() {
        assert_eq!(parse_tz_offset_hhmm("+0800"), Some(28800));
        assert_eq!(parse_tz_offset_hhmm("-0530"), Some(-19800));
        assert_eq!(parse_tz_offset_hhmm("+0000"), Some(0));
        assert_eq!(parse_tz_offset_hhmm("UTC"), None);
        assert_eq!(parse_tz_offset_hhmm("+1500"), None);
        assert_eq!(parse_tz_offset_hhmm("+0860"), None);

        // 2026-01-01 00:30:00 UTC -> 2026-01-01 08:30:00 UTC+8
        let ts = 1767227400u64;
        assert_eq!(unix_to_civil_with_offset(ts, 0), (2026, 1, 1, 0, 30, 0));
        assert_eq!(
            unix_to_civil_with_offset(ts, 28800),
            (2026, 1, 1, 8, 30, 0)
        );
        // 2026-01-01 00:30:00 UTC -> 2025-12-31 19:30:00 UTC-5
        assert_eq!(
            unix_to_civil_with_offset(ts, -18000),
            (2025, 12, 31, 19, 30, 0)
        );
    }

    #[test]
    fn test_op13_power_cap_100w_150w_ufcs_and_55w_pps() {
        assert_eq!(cap_from_power(100_000), 9100);
        assert_eq!(cap_from_power(120_000), 10909);
        assert_eq!(cap_from_power(150_000), 13636);
        assert_eq!(cap_from_power(55_000), 5000);

        let ufcs_100 = cap_for_proto_with_imax(15, 100_000, 100_000, 13700, 5000, 9100).unwrap();
        assert_eq!(ufcs_100.cap_ma, 9100);
        // >100W head with stale 9100 DT cap: ignored so 150W isn't pinned at 9100
        let ufcs_150 = cap_for_proto_with_imax(15, 150_000, 150_000, 13700, 5000, 9100).unwrap();
        assert_eq!(ufcs_150.cap_ma, 13636);
        // 55W PPS capped by PPS_CAP_MAX=5000
        let pps = cap_for_proto_with_imax(8, 65_000, 55_000, 13700, 5000, 0).unwrap();
        assert_eq!(pps.cap_ma, 5000);
    }

    #[test]
    fn test_op13_defaults_and_comment_preserving_update() {
        let (base, env) = make_temp_env("cfg");
        let cfg = Config::parse_file(&env.conf_path);
        assert!(cfg.validate().is_ok());
        // OnePlus 13 defaults: full_hook enabled by default
        assert_eq!(cfg.full_hook_enable, 1);
        assert_eq!(cfg.ladder_hook_enable, 1);

        // All protocols disabled rejected
        let mut bad = cfg.clone();
        bad.ufcs_enable = 0;
        bad.vooc_enable = 0;
        bad.pps_enable = 0;
        assert_eq!(bad.validate().unwrap_err().code, "all_protocols_disabled");
        assert!(!bad.enforce_protocol_safety());
        assert_eq!(bad.pps_enable, 1);

        // PPS setpoint > 4490 without ladder hook rejected; sanitize clamps to 4480mV on OP13
        let mut bad2 = cfg.clone();
        bad2.ladder_hook_enable = 0;
        bad2.pps_setpoint = 4550;
        assert_eq!(bad2.validate().unwrap_err().code, "pps_sp_needs_ladder");
        bad2.sanitize();
        assert_eq!(bad2.pps_setpoint, 4480);

        // Comment-preserving in-place update
        assert!(conf_update_keys(
            &env,
            &[
                "THERMAL_TARGET=435".to_string(),
                "BYPASS_FORCE_BUCK=1".to_string()
            ],
            false
        ));
        let txt = fs::read_to_string(&env.conf_path).unwrap();
        assert!(txt.contains("THERMAL_TARGET=435\n"));
        assert!(txt.contains("BYPASS_FORCE_BUCK=1\n"));
        assert!(txt.contains("# ---- 智能温控"));
        let reparsed = Config::parse_file(&env.conf_path);
        assert_eq!(reparsed.thermal_target, 435);
        assert_eq!(reparsed.bypass_force_buck, 1);

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_conf_meta_sig_detects_change() {
        let (base, env) = make_temp_env("meta");
        let sig1 = file_meta_sig(&env.conf_path);
        assert!(sig1.is_some());
        assert!(conf_update_keys(
            &env,
            &["THERMAL_TARGET=430".to_string(), "CAP_MAX=9100".to_string()],
            false
        ));
        let sig2 = file_meta_sig(&env.conf_path);
        assert!(sig2.is_some());
        assert_ne!(sig1, sig2);
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_votable_idempotent_no_blind_write_storm() {
        let (base, env) = make_temp_env("idemp");
        let fa = env.vot_dir.join("UFCS_DISABLE/force_active");
        let fv = env.vot_dir.join("UFCS_DISABLE/force_val");
        // Set read-only 0444; since values are already 0/0, set_disable_node(0) must skip write & chmod
        fs::set_permissions(&fa, fs::Permissions::from_mode(0o444)).unwrap();
        fs::set_permissions(&fv, fs::Permissions::from_mode(0o444)).unwrap();
        assert!(set_disable_node(&env, "UFCS_DISABLE", 0));

        // Transition 0 -> 1 writes and leaves 0444
        assert!(set_disable_node(&env, "UFCS_DISABLE", 1));
        assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "1");
        assert_eq!(fs::read_to_string(&fv).unwrap().trim(), "1");
        assert_eq!(fs::metadata(&fa).unwrap().permissions().mode() & 0o777, 0o444);

        // clear_all_forces resets UFCS_DISABLE back to 0/0 while respecting keep_chg_disable
        assert!(set_disable_node(&env, "CHG_DISABLE", 1));
        clear_all_forces(&env, true);
        assert_eq!(fs::read_to_string(&fa).unwrap().trim(), "0");
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
                .unwrap()
                .trim(),
            "1"
        );
        clear_all_forces(&env, false);
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("CHG_DISABLE/force_active"))
                .unwrap()
                .trim(),
            "0"
        );
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_shell_back_tz_cache_and_invalidation() {
        let (base, env) = make_temp_env("tzcache");
        let tz1 = find_shell_back_tz(&env).unwrap();
        assert!(tz1.ends_with("thermal_zone42"));
        assert!(env.shell_back_cache_file().is_file());

        // Second lookup uses cache and validates type
        let tz2 = find_shell_back_tz(&env).unwrap();
        assert_eq!(tz1, tz2);

        // Invalidate zone42 type and add zone99 -> cache self-heals
        fs::write(tz1.join("type"), "other_zone\n").unwrap();
        let z99 = env.thermal_root.join("thermal_zone99");
        fs::create_dir_all(&z99).unwrap();
        fs::write(z99.join("type"), "shell_back\n").unwrap();
        fs::write(z99.join("emul_temp"), "0\n").unwrap();
        let tz3 = find_shell_back_tz(&env).unwrap();
        assert!(tz3.ends_with("thermal_zone99"));
        assert_eq!(
            fs::read_to_string(env.shell_back_cache_file())
                .unwrap()
                .trim(),
            tz3.to_string_lossy()
        );
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_insmod_crash_loop_guard() {
        let (base, env) = make_temp_env("koguard");
        let ko = env.mod_dir.join("bin/cvchg.ko");
        fs::create_dir_all(ko.parent().unwrap()).unwrap();
        fs::write(&ko, b"fake-ko-v1").unwrap();
        let guard = env.ko_guard_file();

        let sig1 = ko_guard_signature(&ko, "6.6.118-op13");
        assert!(!should_skip_insmod(&guard, &sig1));

        // Simulate panic before insmod returned
        fs::write(&guard, format!("{}\n", sig1)).unwrap();
        assert!(should_skip_insmod(&guard, &sig1));

        // After kernel OTA or module update, signature changes -> retries insmod
        let sig_new_kernel = ko_guard_signature(&ko, "6.6.119-op13");
        assert!(!should_skip_insmod(&guard, &sig_new_kernel));
        fs::write(&ko, b"fake-ko-v2-longer").unwrap();
        let sig_new_ko = ko_guard_signature(&ko, "6.6.118-op13");
        assert!(!should_skip_insmod(&guard, &sig_new_ko));

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_plc_bypass_detection_sysfs_and_voter_fallback() {
        let (base, env) = make_temp_env("plc");
        assert_eq!(plc_bypass_status(&env), (false, "2".to_string()));
        fs::write(&env.plc_file, "status=3\n").unwrap();
        assert_eq!(plc_bypass_status(&env), (true, "3".to_string()));
        fs::write(&env.plc_file, "status=4\n").unwrap();
        assert_eq!(plc_bypass_status(&env), (true, "4".to_string()));
        fs::remove_file(&env.plc_file).unwrap();
        fs::write(
            env.vot_dir.join("WIRED_CHARGING_DISABLE/status"),
            "WIRED_CHARGING_DISABLE: PLC_VOTER: en=1, v=1\n",
        )
        .unwrap();
        assert_eq!(plc_bypass_status(&env), (true, "voter".to_string()));
        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_thermal_velocity_pi_control() {
        let mut th = ThermalState::default();
        let c1 = th.step(380, 9100, 910, 450, 10_000, false, false, true, 6000);
        assert_eq!(c1, 9100);
        for step in 1..=5 {
            let ts = 10_000 + step * 5000;
            let temp = 380 + (step as i64) * 17; // 397..465
            th.step(temp, 9100, 910, 450, ts, false, false, true, 6000);
        }
        assert!(th.ceil < 9100, "thermal ceiling must derate on overheat");
        assert!(th.pred >= 465, "predicted temp must extrapolate upward only");
    }

    #[test]
    fn test_pid_and_pps_envelope_and_thresholds() {
        let cfg = Config::default();
        let eff_pps = compute_eff_thresholds(&cfg, 8);
        assert_eq!(eff_pps.setpoint, 4550);
        assert_eq!(eff_pps.ladder_mv, 4565);

        let eff_ufcs = compute_eff_thresholds(&cfg, 15);
        assert_eq!(eff_ufcs.setpoint, 4560);
        assert_eq!(eff_ufcs.ladder_mv, 4570);

        let mut g = GaugeTracker::default();
        g.update(4535, 3200, 1000);
        g.update(4548, 3200, 2000); // fresh, dv=+13 >= 10, 4548+13 >= 4550 -> pre-brake
        let env_ma = compute_pps_envelope(&eff_pps, &g, 8, 4548, 3200, 80, false, true);
        assert_eq!(env_ma, 2950);

        let mut pid = PidState::default();
        let out = pid.step(
            &cfg, &eff_pps, &g, 8, 4548, 3200, 80, false, false, 5000, 5000, 1000, env_ma, 3500,
            3500,
        );
        assert!(out.target_current <= env_ma);
        assert!(out.should_write);
    }

    #[test]
    fn test_netlink_uevent_matcher_and_csv_validator() {
        let pkt = b"change@/devices/platform/usb\0ACTION=change\0SUBSYSTEM=power_supply\0POWER_SUPPLY_ONLINE=1\0";
        assert!(uevent_is_power_supply(pkt));
        let other = b"change@/devices/virtual/thermal\0SUBSYSTEM=thermal\0";
        assert!(!uevent_is_power_supply(other));

        assert!(validate_csv_name("cvchg-run-1700000000.csv"));
        assert!(validate_csv_name("cvchg-run-1700000000.csv.gz"));
        assert!(!validate_csv_name("../cvchg-run-1.csv"));
        assert!(!validate_csv_name("cvchg-run-abc.csv"));
    }

    #[test]
    fn test_webui_end_to_end_all_commands() {
        let (base, env) = make_temp_env("webui");
        let blog = read_battery_log(&env).unwrap();
        assert_eq!(blog.vbat_mv, 4420);
        assert_eq!(blog.ibat_ma, 6800);
        assert!(!blog.discharging);
        assert_eq!(blog.charge_type, 15);
        assert_eq!(blog.batt_fcc, 5900);

        // status
        let (rc, out) = dispatch_webui(&env, &["status".into()]);
        assert_eq!(rc, 0);
        assert!(out.contains("RESULT=ok\n"));
        assert!(out.contains("DYN_CAP=9100\n"));
        assert!(out.contains("PACK_MW=60112\n"));
        assert!(out.contains("CFG_FULL_HOOK_ENABLE=1\n"));
        assert!(out.contains("PDO_STAT=1 456 24 0 10880 1 0 0 0\n"));

        // nodes & diag & logs
        let (rc, nodes) = dispatch_webui(&env, &["nodes".into()]);
        assert_eq!(rc, 0);
        assert!(nodes.contains("MMI=1\n"));
        assert!(nodes.contains("FAV=UFCS_CURR|0|0\n"));

        let (rc, logs) = dispatch_webui(&env, &["logs".into(), "50".into()]);
        assert_eq!(rc, 0);
        assert!(logs.contains("(暂无日志)"));

        // set_conf (protocol + bypass buck atomically synced under conf_lock)
        let (rc, out) = dispatch_webui(
            &env,
            &[
                "set_conf".into(),
                "THERMAL_TARGET=440".into(),
                "PPS_ENABLE=0".into(),
                "BYPASS_FORCE_BUCK=1".into(),
            ],
        );
        assert_eq!(rc, 0);
        assert!(out.contains("RESULT=ok\n"));
        assert!(out.contains("REPLUG_REQUIRED=1\n"));
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("PPS_DISABLE/force_val"))
                .unwrap()
                .trim(),
            "1"
        );
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("PLC_FORCE_BUCK/force_active"))
                .unwrap()
                .trim(),
            "1"
        );

        // set_hook rejects direct enable (=1), allows emergency disable (=0) & reset (=1)
        let (rc, out) = dispatch_webui(&env, &["set_hook".into(), "full".into(), "1".into()]);
        assert_eq!(rc, 1);
        assert!(out.contains("CODE=use_set_conf"));
        let (rc, _) = dispatch_webui(&env, &["set_hook".into(), "full".into(), "0".into()]);
        assert_eq!(rc, 0);

        // Write a 200-row CSV and verify diag, csv_read downsampling, export, csv_delete
        let csv_name = "cvchg-run-1735000000.csv";
        let mut csv_buf =
            String::from("epoch,soc,vbat_mv,ibat_ma,temp01,vbus_mv,chgtype,target_ma,note\n");
        for i in 0..200 {
            let ts = 1735000000 + i * 5;
            let soc = 20 + (i * 60 / 200);
            let vbat = 4200 + i;
            let ibat = 8000 - i * 20;
            let note = if i == 100 {
                "CV_ONLY"
            } else {
                "adj=1 err=20 int=5"
            };
            csv_buf.push_str(&format!(
                "{}.000000000,{},{},{},{},10800,15,{},{}\n",
                ts,
                soc,
                vbat,
                ibat,
                380 + (i / 10),
                ibat,
                note
            ));
        }
        fs::write(env.log_dir.join(csv_name), &csv_buf).unwrap();

        let (rc, diag) = dispatch_webui(&env, &["diag".into()]);
        assert_eq!(rc, 0);
        assert!(diag.contains(&format!("CSV={}|200\n", csv_name)));

        let (rc, out) = dispatch_webui(&env, &["csv_read".into(), csv_name.into()]);
        assert_eq!(rc, 0);
        assert!(out.contains("ROWS=200\n"));
        assert!(out.contains("CV_ONLY_SOC=50\n"));
        let body = out.split("---BEGIN---\n").nth(1).unwrap();
        assert_eq!(body.lines().count(), 160);

        let (rc, exp) = dispatch_webui(&env, &["export".into(), "csv".into(), csv_name.into()]);
        assert_eq!(rc, 0);
        assert!(exp.contains("RESULT=ok\n"));
        assert!(env.export_dir.join(csv_name).is_file());

        let (rc, out) = dispatch_webui(&env, &["csv_delete".into(), csv_name.into()]);
        assert_eq!(rc, 0);
        assert!(out.contains("RESULT=ok\n"));
        assert!(!env.log_dir.join(csv_name).exists());

        // reset_conf restores defaults & releases protocol disables
        let (rc, out) = dispatch_webui(&env, &["reset_conf".into()]);
        assert_eq!(rc, 0);
        assert!(out.contains("RESULT=ok\n"));
        assert_eq!(
            fs::read_to_string(env.vot_dir.join("PPS_DISABLE/force_active"))
                .unwrap()
                .trim(),
            "0"
        );

        // clear_forces & unknown_cmd
        let (rc, _) = dispatch_webui(&env, &["clear_forces".into()]);
        assert_eq!(rc, 0);
        let (rc, out) = dispatch_webui(&env, &["nonexistent".into()]);
        assert_eq!(rc, 1);
        assert!(out.contains("CODE=unknown_cmd"));

        let _ = fs::remove_dir_all(&base);
    }

    #[test]
    fn test_other_service_excludes_ancestors_and_descendants() {
        let mut ppid = HashMap::new();
        ppid.insert(100, 1);
        ppid.insert(200, 100);
        ppid.insert(300, 200);
        assert!(!has_other_service_in_tree(300, &[200], &ppid));
        ppid.insert(301, 300);
        assert!(!has_other_service_in_tree(300, &[200, 301], &ppid));
        ppid.insert(400, 1);
        assert!(has_other_service_in_tree(300, &[200, 400], &ppid));
    }

    #[test]
    fn test_classify_module_argv_and_trailing_slash() {
        assert_eq!(
            normalize_dir(PathBuf::from("/data/adb/modules/cvchg/")),
            PathBuf::from("/data/adb/modules/cvchg")
        );
        assert_eq!(normalize_dir(PathBuf::from("/")), PathBuf::from("/"));

        let md = "/data/adb/modules/cvchg/";
        assert_eq!(
            classify_module_argv(
                md,
                &[
                    "/data/adb/modules/cvchg/bin/cvchg".into(),
                    "service".into()
                ]
            ),
            Some("service")
        );
        assert_eq!(
            classify_module_argv(
                md,
                &["/data/adb/modules/cvchg/bin/cvchg".into(), "run".into()]
            ),
            Some("run")
        );
        assert_eq!(
            classify_module_argv(
                md,
                &["/data/adb/modules/cvchg/bin/cvchg".into(), "wait".into()]
            ),
            Some("wait")
        );
        assert_eq!(
            classify_module_argv(
                md,
                &[
                    "/data/adb/modules/cvchg/bin/cvchg".into(),
                    "service-daemon".into()
                ]
            ),
            None
        );
        assert_eq!(
            classify_module_argv(
                md,
                &[
                    "/data/adb/modules/cvchg/bin/cvchg".into(),
                    "webui".into(),
                    "status".into()
                ]
            ),
            None
        );
        assert_eq!(
            classify_module_argv(
                md,
                &["sh".into(), "/data/adb/modules/cvchg/service.sh".into()]
            ),
            Some("service")
        );
        assert_eq!(
            classify_module_argv(
                md,
                &[
                    "sh".into(),
                    "-c".into(),
                    "ps | grep /data/adb/modules/cvchg/service.sh".into()
                ]
            ),
            None
        );
    }

    #[test]
    fn test_vbat_sanity_guard_and_op13_pps_no_ko_clamp() {
        assert!(is_valid_cell_vbat_mv(4420));
        assert!(!is_valid_cell_vbat_mv(8840));
        assert!(!is_valid_cell_vbat_mv(4420000));
        assert!(!is_valid_cell_vbat_mv(0));

        let cfg = Config::default(); // PPS_SETPOINT=4550
        let with_ko = compute_eff_thresholds_with_ladder(&cfg, 8, true);
        assert_eq!(with_ko.setpoint, 4550);
        let without_ko = compute_eff_thresholds_with_ladder(&cfg, 8, false);
        assert_eq!(without_ko.setpoint, PPS_SAFE_CLAMP_NO_LADDER_MV);
        assert_eq!(without_ko.setpoint, 4480);
        // UFCS stays untouched at 4560mV
        let ufcs_without_ko = compute_eff_thresholds_with_ladder(&cfg, 15, false);
        assert_eq!(ufcs_without_ko.setpoint, 4560);
    }
}
