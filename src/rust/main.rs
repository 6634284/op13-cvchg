// SPDX-License-Identifier: GPL-2.0-only
// cvchg — Oplus-family multi-device constant-voltage charging controller (Rust).
// Architecture inspired by mingzun09/op13-cvchg (GPL-2.0-only).

mod bundle;
mod config;
mod control;
mod device;
mod netlink;
mod power;
mod service;
mod sys;
mod units;
mod webui;

use std::process::ExitCode;

use crate::config::{check_conf_file, conf_write_default_for_policy};
use crate::control::run_controller;
use crate::device::{check_platform_support, run_recon, DevicePolicy};
use crate::netlink::wait_for_charger;
use crate::service::{run_post_fs_data, run_service, run_service_daemon, run_uninstall};
use crate::sys::{SysEnv, MODULE_VERSION};
use crate::webui::dispatch_webui;

fn usage_text() -> String {
    format!(
        "cvchg {} — Oplus-family multi-device constant-voltage charging controller\n\
         Usage:\n  \
           cvchg run              Run constant-voltage & thermal controller\n  \
           cvchg wait [0|1]       Zero-polling netlink USB plug listener (default 1)\n  \
           cvchg service          Boot daemon (multi-KMI insmod + wait + run + failsafe guard)\n  \
           cvchg service-daemon   Spawn detached background service daemon (reparented)\n  \
           cvchg post-fs-data     Early boot stale state cleanup\n  \
           cvchg uninstall        Stop service, restore nodes/hooks, rmmod\n  \
           cvchg recon            Read-only hardware, topology, FV & GKI CRC reconnaissance\n  \
           cvchg bundle [csv]     Export sanitized diagnostic .zip bundle to EXPORT_DIR\n  \
           cvchg check-platform   Verify Oplus oplus_chg_v2 votables (used by customize.sh)\n  \
           cvchg init-conf        Generate device-calibrated default cvchg.conf\n  \
           cvchg check-conf       Read-only safety check of cvchg.conf against active device policy\n  \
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
        "recon" => {
            print!("{}", run_recon(&env));
            0
        }
        "bundle" => {
            let mut bargs = vec!["export".to_string(), "bundle".to_string()];
            bargs.extend_from_slice(&args[2..]);
            let (code, output) = dispatch_webui(&env, &bargs);
            print!("{}", output);
            code
        }
        "check-platform" => match check_platform_support(&env) {
            Ok(()) => {
                let policy = DevicePolicy::resolve(&env, 0);
                println!(
                    "platform ok: model={} series={} profile={} ufcs_cap={}mA pps_cap={}mA",
                    policy.model,
                    policy.cell_series.as_str(),
                    policy.profile_label,
                    policy.ufcs_cap_max.0,
                    policy.pps_cap_max.0
                );
                0
            }
            Err(msg) => {
                eprintln!("{}", msg);
                1
            }
        },
        "init-conf" => {
            let policy = DevicePolicy::resolve(&env, 0);
            if conf_write_default_for_policy(&env, &policy, false) {
                println!(
                    "init-conf ok: model={} series={} profile={} fv={}mV",
                    policy.model,
                    policy.cell_series.as_str(),
                    policy.profile_label,
                    policy.fv_default.0
                );
                0
            } else {
                eprintln!("init-conf failed: cannot write {}", env.conf_path.display());
                1
            }
        }
        "check-conf" => {
            let (code, output) = check_conf_file(&env);
            print!("{}", output);
            code
        }
        "webui" => {
            let (code, output) = dispatch_webui(&env, &args[2..]);
            print!("{}", output);
            code
        }
        "--version" | "-V" | "version" => {
            println!("cvchg {} (Rust / Oplus multi-device)", MODULE_VERSION);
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
mod tests;
