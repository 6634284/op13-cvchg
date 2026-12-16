/* cvchg MIUIX WebUI 前端控制逻辑 */
(function () {
  "use strict";

  var DEFAULT_MODULE_DIR = "/data/adb/modules/cvchg";
  var POLL_MS = 2500;
  var OP_TIMEOUT_MS = 25000;
  var CSV_NAME_RE = /^cvchg-run-[0-9]{1,20}\.csv(\.gz)?$/;

  function $(id) { return document.getElementById(id); }

  // 安全的 addEventListener：元素缺失只告警不抛错，避免单点缺失阻断后续事件绑定
  function onEl(id, ev, fn, opts) {
    var el = typeof id === "string" ? $(id) : id;
    if (!el) { console.warn("[bind] 缺少元素 #" + id + " ,已跳过 " + ev); return null; }
    el.addEventListener(ev, fn, opts);
    return el;
  }

  var PROTO_MAP = {
    "0": "未接入",
    "1": "USB SDP",
    "2": "USB CDP",
    "4": "DCP 5V",
    "6": "PD (不接管)",
    "8": "PPS",
    "14": "SVOOC (不接管)",
    "15": "UFCS"
  };

  var PHASE_MAP = {
    engaged:      { text: "控充接管", cls: "ok" },
    cv_only:      { text: "CV 只降不升", cls: "ok" },
    terminated:   { text: "满充待拔线", cls: "ok" },
    done_full:    { text: "满充待拔线", cls: "ok" },
    waiting_plug: { text: "等待插电", cls: "" },
    boot_delay:   { text: "启动缓冲", cls: "warn" },
    hard_red:     { text: "红线降流", cls: "warn" },
    emerg:        { text: "急降保护", cls: "warn" },
    bus_drop:     { text: "掉 5V 释放", cls: "warn" },
    drop_latched: { text: "掉 5V 熔断", cls: "warn" },
    high_temp:    { text: "高温交还原厂", cls: "warn" },
    bypass:       { text: "系统旁路供电", cls: "warn" },
    unsupported:  { text: "协议旁路", cls: "offline" },
    no_cap:       { text: "功率未知旁路", cls: "offline" },
    failsafe:     { text: "FAILSAFE 锁存", cls: "danger" },
    stopped:      { text: "服务已停用", cls: "offline" },
    idle:         { text: "待机", cls: "offline" }
  };

  var ERR_MAP = {
    cvchg_not_loaded: "cvchg 内核模块未加载",
    invalid_temp_bounds: "高温退回阈值无效：需满足 30°C ≤ 恢复 < 退回 ≤ 50°C",
    invalid_value: "参数超出安全校验范围，请检查输入",
    fv_lt_setpoint: "FV 节点上限 FV_TARGET 不能小于恒压目标 SETPOINT",
    pps_sp_needs_ladder: "关闭阶梯钩子前，请先将 PPS_SETPOINT 降至 ≤4490mV",
    write_failed: "写入配置或节点失败",
    lock_busy: "配置文件正被占用，请稍后重试",
    not_found: "目标文件不存在",
    invalid_filename: "无效的记录文件名",
    csv_in_use: "当前记录正在写入中，请先停止充电接管后再删除",
    delete_failed: "删除记录文件失败",
    mkdir_failed: "创建 Download 导出目录失败",
    copy_failed: "导出复制失败",
    no_ksu: "未检测到 KernelSU WebUI 环境",
    unknown_key: "未知配置键名",
    invalid_arg: "命令参数无效",
    unknown_cmd: "未知后端命令",
    timeout: "命令执行超时，请稍后重试",
    spawn_error: "后台命令启动失败",
    service_start_failed: "启动控制服务失败，请查看运行日志",
    all_protocols_disabled: "至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS",
    use_set_conf: "请通过配置开关修改内核钩子，禁止直接启用内核节点",
    controller_running: "充电中请先停止接管"
  };

  var CSV_SERIES_META = [
    { key: "power",   label: "功率", unit: "W",  color: "var(--mx-primary)", dec: 1 },
    { key: "current", label: "电流", unit: "mA", color: "var(--mx-curr)",    dec: 0 },
    { key: "temp",    label: "温度", unit: "°C", color: "var(--mx-amber)",   dec: 1 },
    { key: "soc",     label: "SOC",  unit: "%",  color: "var(--mx-soc)",     dec: 0 },
    { key: "vbat",    label: "电压", unit: "V",  color: "var(--mx-green)",   dec: 3 }
  ];

  // Tab 2 全部表单字段统一定义：[confKey, inputId, label, scale, defaultVal, isHv]
  var FORM_FIELDS = [
    ["THERMAL_TARGET",          "inThermalTarget",    "目标平衡温度",             10, 450,   false],
    ["DERATE_FLOOR_MA",         "inThermalFloor",     "温控最低电流",             1,  910,   false],
    ["SHELL_TEMP_INJECT_VAL",   "inShellInjectVal",   "自定义注入壳温",           10, 360,   false],
    ["ENGAGE_MAX_TEMP",         "inEngageMaxTemp",    "退回阈值 MAX_TEMP",        10, 500,   false],
    ["ENGAGE_RESUME_TEMP",      "inEngageResumeTemp", "恢复阈值 RESUME_TEMP",     10, 480,   false],
    ["CAP_MAX",                 "inCapMax",           "CAP_MAX",                 1,  13700, false],
    ["PPS_CAP_MAX",             "inPpsCapMax",        "PPS_CAP_MAX",             1,  5000,  false],
    ["SOC_CV_ONLY",             "inSocCv",            "SOC_CV_ONLY",             1,  85,    false],
    ["VBAT_CV_ONLY",            "inVbatCv",           "VBAT_CV_ONLY",            1,  4560,  false],
    ["MAX_REENGAGE",            "inMaxReengage",      "MAX_REENGAGE",            1,  3,     false],
    ["TIMER_RESET_INTERVAL",    "inTrInterval",       "TIMER_RESET_INTERVAL",    1,  180,   false],
    ["TIMER_RESET_SOC",         "inTrSoc",            "TIMER_RESET_SOC",         1,  80,    false],
    ["TIMER_RESET_MAX",         "inTrMax",            "TIMER_RESET_MAX",         1,  8,     false],
    ["TIMER_RESET_PULSE_MS",    "inTrPulse",          "TIMER_RESET_PULSE_MS",    1,  2000,  false],
    ["TIMER_RESET_VBAT_MARGIN", "inTrMargin",         "TIMER_RESET_VBAT_MARGIN", 1,  50,    false],
    ["KP",                      "inKp",               "KP",                      1,  2,     false],
    ["KI",                      "inKi",               "KI",                      1,  1,     false],
    ["KD",                      "inKd",               "KD",                      1,  6,     false],
    ["TERM_CURR",               "inTermCurr",         "TERM_CURR",               1,  1100,  false],
    ["TERM_SOC",                "inTermSoc",          "TERM_SOC",                1,  100,   false],
    ["FULL_HOOK_MAX_TEMP",      "inFullHookTemp",     "FULL_HOOK_MAX_TEMP",      10, 500,   false],
    ["LADDER_MV_MARGIN",        "inLadderMargin",     "LADDER_MV_MARGIN",        1,  15,    false],
    ["RAMP_COARSE_MA",          "inRampCoarse",       "RAMP_COARSE_MA",          1,  500,   false],
    ["RAMP_COARSE_BELOW_PCT",   "inRampPct",          "RAMP_COARSE_BELOW_PCT",   1,  85,    false],
    ["TERM_COUNT",              "inTermCount",        "TERM_COUNT",              1,  3,     false],
    ["GAUGE_RATE",              "inGaugeRate",        "GAUGE_RATE",              1,  1000,  false],
    ["VOTABLE_DIV",             "inVotableDiv",       "VOTABLE_DIV",             1,  1,     false],
    ["SETPOINT",                "inSetpoint",         "SETPOINT",                1,  4560,  true],
    ["PPS_SETPOINT",            "inPpsSetpoint",      "PPS_SETPOINT",            1,  4550,  true],
    ["FV_TARGET",               "inFvTarget",         "FV_TARGET",               1,  4560,  true],
    ["WARN_ZONE",               "inWarnZone",         "WARN_ZONE",               1,  4500,  true],
    ["STOP_ZONE",               "inStopZone",         "STOP_ZONE",               1,  4530,  true],
    ["VOLT_MAX",                "inVoltMax",          "VOLT_MAX",                1,  4565,  true],
    ["HARD_RED",                "inHardRed",          "HARD_RED",                1,  4570,  true],
    ["FAILSAFE",                "inFailsafe",         "FAILSAFE",                1,  4575,  true],
    ["FAILSAFE_HOLD_TICKS",     "inFsHold",           "FAILSAFE_HOLD_TICKS",     1,  3,     true],
    ["FAILSAFE_RECOVER_MV",     "inFsRecover",        "FAILSAFE_RECOVER_MV",     1,  4200,  true]
  ];

  var NOTE_EVENT_MAP = {
    BUS_DROP:          "掉 5V 释放",
    HARD_RED:          "硬红线降流",
    EMERG:             "急降保护",
    FAILSAFE:          "FAILSAFE 过压锁存",
    FAILSAFE_HOLD:     "FAILSAFE 锁存保持",
    FAILSAFE_RECOVER:  "FAILSAFE 解锁恢复",
    CV_ONLY:           "进入 CV 只降不升",
    TIMER_START:       "开始 Timer Reset",
    TIMER_DONE:        "Timer Reset 完成",
    TIMER_RESET:       "触发 Timer Reset",
    PROTO_LOST:        "协议掉线重协商",
    LADDER_DEAD:       "阶梯钩子停写",
    LADDER_NOHOOK:     "阶梯钩子未注册",
    DONE_FULL_RESUME:  "电量回落恢复接管",
    REENGAGE:          "重新接管",
    "RE-ENGAGE":       "重新接管",
    HIGH_TEMP_RELEASE: "高温退回原厂",
    HIGH_TEMP_HOLD:    "高温保持",
    HIGH_TEMP_RESUME:  "高温恢复",
    TERMINATE:         "满充终止",
    ENGAGE:            "开始接管"
  };

  var state = {
    tab: "overview",
    status: null,
    formBaseline: null,
    dirty: false,
    hvUnlocked: false,
    logFilter: "all",
    rawLogs: "",
    csvLoaded: false,
    csvLoading: false,
    csvPoints: [],
    csvDetail: null,
    csvSeries: { power: true, current: true, temp: true, soc: false, vbat: false },
    csvScrubIdx: null,
    busy: false
  };

  var csvDetailPlot = null;
  var scrubX = 0, scrubPending = false;
  var csvScrubbing = false;
  var csvScrubEls = null;
  var csvReadoutEls = null;
  var csvSheetBusy = false;
  var csvSheetTimer = null;

  var moduleDir = resolveModuleDir();
  var cbSeq = 0;
  var toastTimer = null;
  var polling = false;
  var statusGen = 0;
  var mutationGen = 0;
  var csvLoadGen = 0;
  var mutationQueue = Promise.resolve();
  var pendingMutationCount = 0;
  var pendingSwitches = {};
  var modalCallback = null;
  var lastNoticeKey = null;
  var lastCsvListKey = null;
  var lastNodesKey = "";
  var nodeRowRefs = [];

  function dSvgRect(svg) { try { return svg.getBoundingClientRect(); } catch (e) { return { left: 0, width: 0 }; } }

  function hasKsu() {
    return !!(window.ksu && (typeof window.ksu.spawn === "function" || typeof window.ksu.exec === "function"));
  }

  function hasKsuSpawn() {
    return !!(window.ksu && typeof window.ksu.spawn === "function");
  }

  function isSafeDir(dir) {
    return typeof dir === "string" && dir.length > 0 && dir.length <= 200 &&
      dir.charAt(0) === "/" && dir.indexOf("..") < 0 && /^\/[A-Za-z0-9_.\/-]+$/.test(dir);
  }

  function isValidCsvName(name) {
    return typeof name === "string" && CSV_NAME_RE.test(name);
  }

  function resolveModuleDir() {
    var dir = "";
    try {
      if (window.ksu && typeof window.ksu.moduleInfo === "function") {
        var info = window.ksu.moduleInfo();
        if (info && typeof info === "object") {
          dir = info.moduleDir || info.dir || info.path || "";
        } else if (typeof info === "string") {
          var m = info.match(/"moduleDir"\s*:\s*"([^"]+)"/);
          if (m) dir = m[1];
        }
      }
    } catch (e) { dir = ""; }
    return isSafeDir(dir) ? dir : DEFAULT_MODULE_DIR;
  }

  // 通过 KernelSU WebViewInterface.spawn 真异步执行命令，避免 ksu.exec 同步阻塞 WebView JS 主线程
  function execViaSpawn(cmd, timeoutMs) {
    return new Promise(function (resolve) {
      var name = "__cvchg_sp_" + (++cbSeq) + "_" + Date.now();
      var done = false;
      var outLines = [];
      var errLines = [];
      var timer = setTimeout(function () { finish(-2, outLines.join("\n"), "timeout"); }, timeoutMs);

      function finish(code, out, err) {
        if (done) return;
        done = true;
        clearTimeout(timer);
        try { delete window[name]; } catch (e) { window[name] = undefined; }
        var numCode = (code === null || code === undefined || code === "") ? -1 : Number(code);
        if (!isFinite(numCode)) numCode = -1;
        resolve({
          code: numCode,
          out: out == null ? "" : String(out),
          err: err == null ? "" : String(err)
        });
      }

      window[name] = {
        stdout: {
          emit: function (ev, data) {
            if (ev === "data" && data != null) outLines.push(String(data));
          }
        },
        stderr: {
          emit: function (ev, data) {
            if (ev === "data" && data != null) errLines.push(String(data));
          }
        },
        emit: function (ev, arg) {
          if (ev === "exit") {
            finish(arg, outLines.join("\n"), errLines.join("\n"));
          } else if (ev === "error") {
            finish(-1, outLines.join("\n"), String(arg || "spawn_error"));
          }
        }
      };

      try {
        window.ksu.spawn(cmd, "[]", "{}", name);
      } catch (e) {
        finish(-1, "", String((e && e.message) || e));
      }
    });
  }

  function execAsync(cmd, timeoutMs) {
    timeoutMs = timeoutMs || OP_TIMEOUT_MS;
    if (!hasKsu()) {
      return Promise.resolve({ code: -1, out: "", err: "no_ksu" });
    }
    if (hasKsuSpawn()) {
      return execViaSpawn(cmd, timeoutMs);
    }
    return new Promise(function (resolve) {
      var name = "__cvchg_cb_" + (++cbSeq) + "_" + Date.now();
      var done = false;
      var timer = setTimeout(function () { finish(-2, "", "timeout"); }, timeoutMs);

      function finish(code, out, err) {
        if (done) return;
        done = true;
        clearTimeout(timer);
        try { delete window[name]; } catch (e) { window[name] = undefined; }
        var numCode = (code === null || code === undefined || code === "") ? -1 : Number(code);
        if (!isFinite(numCode)) numCode = -1;
        resolve({
          code: numCode,
          out: out == null ? "" : String(out),
          err: err == null ? "" : String(err)
        });
      }

      window[name] = function (a, b, c) {
        if (a && typeof a === "object") finish(a.errno, a.stdout, a.stderr);
        else finish(a, b, c);
      };

      try {
        var ret3 = window.ksu.exec(cmd, "{}", name);
        if (ret3 && typeof ret3.then === "function") {
          ret3.then(function (r) {
            if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
            else finish(0, r, "");
          })["catch"](function (e) { finish(-1, "", String(e)); });
        }
      } catch (e3) {
        try {
          var ret2 = window.ksu.exec(cmd, name);
          if (ret2 && typeof ret2.then === "function") {
            ret2.then(function (r) {
              if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
              else finish(0, r, "");
            })["catch"](function (e) { finish(-1, "", String(e)); });
          }
        } catch (e2) {
          try {
            var out = window.ksu.exec(cmd);
            if (out && typeof out.then === "function") {
              out.then(function (r) {
                if (r && typeof r === "object") finish(r.errno, r.stdout, r.stderr);
                else finish(0, r, "");
              })["catch"](function (e1) { finish(-1, "", String(e1)); });
            } else {
              finish(0, String(out == null ? "" : out), "");
            }
          } catch (e1) {
            finish(-1, "", String((e1 && e1.message) || e1));
          }
        }
      }
    });
  }

  function sh(args) {
    return "MODDIR=" + moduleDir + " " + moduleDir + "/bin/cvchg webui " + args;
  }

  // 串行化所有写配置/节点/删除类操作，避免快速连点导致并发写竞争
  function enqueueMutation(fn) {
    pendingMutationCount++;
    var next = mutationQueue.then(fn, fn).then(function () {
      pendingMutationCount = Math.max(0, pendingMutationCount - 1);
    }, function (err) {
      pendingMutationCount = Math.max(0, pendingMutationCount - 1);
      console.error("[mutation]", err);
    });
    mutationQueue = next;
    return next;
  }

  function parseKV(text) {
    var out = {};
    var bodySplit = String(text || "").split(/\r?\n---BEGIN---(?:\r?\n|$)/);
    var head = bodySplit[0];
    var lines = head.split(/\r?\n/);
    for (var i = 0; i < lines.length; i++) {
      var line = lines[i];
      var eq = line.indexOf("=");
      if (eq <= 0) continue;
      var k = line.slice(0, eq).trim();
      if (!/^[A-Z][A-Z0-9_]*$/.test(k)) continue;
      out[k] = line.slice(eq + 1).trim();
    }
    if (bodySplit.length > 1) out._BODY = bodySplit.slice(1).join("\n---BEGIN---\n");
    return out;
  }

  function isCmdOk(res, kv) {
    return !!(res && res.code === 0 && kv && kv.RESULT === "ok");
  }

  function num(v, fallback) {
    if (v === "" || v === null || v === undefined) return fallback !== undefined ? fallback : 0;
    var n = Number(v);
    return isFinite(n) ? n : (fallback !== undefined ? fallback : 0);
  }

  function valOr(v, fallback) {
    return (v !== undefined && v !== null && v !== "") ? v : fallback;
  }

  function readNumInput(id, label, scale) {
    var el = $(id);
    if (!el) return null;
    var raw = String(el.value || "").trim();
    if (!raw) {
      toast("请填写有效数值: " + label);
      return null;
    }
    var n = Number(raw);
    if (!isFinite(n)) {
      toast("数值格式无效: " + label);
      return null;
    }
    // 前端先按 min/max 预校验，避免无效值下发后端
    var mn = el.min !== "" ? Number(el.min) : NaN;
    var mx = el.max !== "" ? Number(el.max) : NaN;
    if (isFinite(mn) && n < mn) { toast(label + " 不能小于 " + el.min); try { el.focus(); } catch (e) {} return null; }
    if (isFinite(mx) && n > mx) { toast(label + " 不能大于 " + el.max); try { el.focus(); } catch (e) {} return null; }
    var val = Math.round(n * (scale || 1));
    if (!isFinite(val) || val < 0 || val > 1e9) {
      toast("数值超出允许范围: " + label);
      return null;
    }
    return val;
  }

  function setBusy(on) {
    state.busy = !!on;
    var bar = $("busyBar");
    if (bar) bar.hidden = !on;
  }

  function toast(msg) {
    var el = $("toast");
    if (!el) return;
    el.textContent = msg;
    el.classList.add("show");
    if (toastTimer) clearTimeout(toastTimer);
    toastTimer = setTimeout(function () { el.classList.remove("show"); }, 2800);
  }

  function syncScrollLock() {
    var bd = $("csvModalBackdrop");
    var mb = $("modalBackdrop");
    var shLayer = $("csvSheet");
    var anyOpen = (bd && !bd.hidden) || (mb && !mb.hidden) || (shLayer && !shLayer.hidden);
    document.documentElement.classList.toggle("modal-open", !!anyOpen);
    document.body.classList.toggle("modal-open", !!anyOpen);
  }

  // touchmove guard：任一弹层打开时，起点落在弹层内容区外的拖动直接拦截，防止穿透滚动底层面板
  document.addEventListener("touchmove", function (e) {
    var bd = $("csvModalBackdrop");
    var mb = $("modalBackdrop");
    var shLayer = $("csvSheet");
    var open = (bd && !bd.hidden) || (mb && !mb.hidden) || (shLayer && !shLayer.hidden);
    if (!open) return;
    var csvSheetEl = bd && !bd.hidden ? bd.querySelector(".csv-modal-sheet") : null;
    var dlgEl = mb && !mb.hidden ? mb.querySelector(".miuix-dialog") : null;
    var pickSheetEl = shLayer && !shLayer.hidden ? shLayer.querySelector(".mx-sheet") : null;
    var t = e.target;
    var inside = (csvSheetEl && csvSheetEl.contains(t)) ||
      (dlgEl && dlgEl.contains(t)) ||
      (pickSheetEl && pickSheetEl.contains(t));
    if (!inside && e.cancelable) e.preventDefault();
  }, { passive: false });

  function openModal(title, body, onConfirm) {
    $("modalTitle").textContent = title;
    $("modalBody").textContent = body;
    modalCallback = onConfirm || null;
    $("modalBackdrop").hidden = false;
    syncScrollLock();
  }

  function closeModal() {
    $("modalBackdrop").hidden = true;
    modalCallback = null;
    syncScrollLock();
  }

  function setSwitch(id, on) {
    var el = $(id);
    if (!el) return;
    el.classList.toggle("on", !!on);
    el.setAttribute("aria-checked", on ? "true" : "false");
  }

  function formatCmdError(res, kv, fallbackMsg) {
    var code = (kv && (kv.CODE || kv.ERR)) || (res && res.err) || "";
    var base = ERR_MAP[code] || (fallbackMsg + (code ? (": " + code) : (res && res.code !== 0 ? (" (exit=" + res.code + ")") : "")));
    if (kv && kv.DETAIL) return base + " (" + kv.DETAIL + ")";
    return base;
  }

  function syncFsRecoverMax(warnMv) {
    var fsEl = $("inFsRecover");
    if (!fsEl) return;
    var w = num(warnMv, 4500);
    if (w < 4200 || w > 4580) w = 4500;
    fsEl.max = String(w);
  }

  function updateProtoRowNodeState(pillId, enabled, disActive, disVal, isHt) {
    var el = $(pillId);
    if (!el) return;
    var forcedOff = (disActive === "1" && disVal === "1");
    el.className = "node-pill";
    if (forcedOff) {
      el.classList.add("warn");
      el.textContent = enabled ? "节点仍禁用(待同步)" : "节点已禁用";
    } else if (!enabled && isHt) {
      el.classList.add("warn");
      el.textContent = "高温放行(延迟生效)";
    } else if (!enabled) {
      el.classList.add("offline");
      el.textContent = "节点未禁用(待同步)";
    } else {
      el.classList.add("ok");
      el.textContent = "节点已放行";
    }
  }

  function updateHookNodePill(pillId, cfgOn, kernelOn, hookLoaded, isHt) {
    var el = $(pillId);
    if (!el) return;
    el.className = "node-pill";
    if (!hookLoaded) {
      el.classList.add("offline");
      el.textContent = "模块未加载";
    } else if (kernelOn) {
      if (cfgOn) {
        el.classList.add("ok");
        el.textContent = "内核生效中";
      } else {
        el.classList.add("warn");
        el.textContent = "待释放关闭";
      }
    } else if (cfgOn && isHt) {
      el.classList.add("warn");
      el.textContent = "高温已暂关";
    } else if (cfgOn) {
      el.classList.add("offline");
      el.textContent = "待接管启用";
    } else {
      el.classList.add("offline");
      el.textContent = "未启用";
    }
  }

  function createNoticeEl(kind, text) {
    var box = document.createElement("div");
    box.className = "notice " + kind;
    var ico = document.createElement("div");
    ico.className = "notice-ico";
    var sp = document.createElement("span");
    sp.textContent = kind === "ok" ? "✓" : (kind === "danger" ? "!" : "i");
    ico.appendChild(sp);
    var msg = document.createElement("div");
    msg.textContent = text;
    box.appendChild(ico);
    box.appendChild(msg);
    return box;
  }

  // full_stat = "seen blocked kprobe_ok"
  function parseFullStat(d) {
    var p = String((d && d.FULL_STAT) || "").trim().split(/\s+/);
    return {
      seen: p.length >= 1 ? num(p[0], 0) : 0,
      blocked: p.length >= 2 ? num(p[1], 0) : 0,
      kprobeOk: p.length >= 3 ? p[2] !== "0" : true
    };
  }
  function fullBlocked(d) {
    return String(parseFullStat(d).blocked);
  }

  // warm_stat = "u_ok u_cap u_act u_orig p_ok p_cap p_act p_orig calls patched skipped"
  function parseWarmStat(d) {
    var p = String((d && d.WARM_STAT) || "").trim().split(/\s+/);
    if (p.length < 11) {
      return { valid: false, uOk: false, uCap: false, uAct: false, uOrig: 0, pOk: false, pCap: false, pAct: false, pOrig: 0, calls: 0, patched: 0, skipped: 0 };
    }
    return {
      valid: true,
      uOk: p[0] === "1", uCap: p[1] === "1", uAct: p[2] === "1", uOrig: num(p[3], 0),
      pOk: p[4] === "1", pCap: p[5] === "1", pAct: p[6] === "1", pOrig: num(p[7], 0),
      calls: num(p[8], 0), patched: num(p[9], 0), skipped: num(p[10], 0)
    };
  }

  // pdo_stat = "ok err_off ready_rn ready_imm online_off has_exit hits recovered skipped"
  function parsePdoStat(d) {
    var p = String((d && d.PDO_STAT) || "").trim().split(/\s+/);
    if (p.length < 9) {
      return { valid: false, ok: false, hits: 0, recovered: 0, skipped: 0 };
    }
    return {
      valid: true,
      ok: p[0] === "1",
      hits: num(p[6], 0),
      recovered: num(p[7], 0),
      skipped: num(p[8], 0)
    };
  }

  function updateWarmNodePill(pillId, d, isHt) {
    var el = $(pillId);
    if (!el) return;
    el.className = "node-pill";
    if (!d || d.HOOK_LOADED !== "1") {
      el.classList.add("offline");
      el.textContent = "模块未加载";
      return;
    }
    var ws = parseWarmStat(d);
    if (ws.valid && !ws.uOk && !ws.pOk) {
      el.classList.add("warn");
      el.textContent = "探针未注册";
    } else if (d.WARM_HOOK === "1") {
      el.classList.add("ok");
      el.textContent = (ws.uAct || ws.pAct) ? "已升至 50.0°C" : "已开启待捕获";
    } else if (isHt) {
      el.classList.add("warn");
      el.textContent = "高温已恢复";
    } else {
      el.classList.add("offline");
      el.textContent = "待插电自动启用";
    }
  }

  function renderKvTwoLine(el, mainText, subText) {
    if (!el) return;
    var mainStr = mainText || "—";
    var subStr = subText || "";
    var sig = mainStr + "\0" + subStr;
    if (el._kvSig === sig) return;
    el._kvSig = sig;
    var frag = document.createDocumentFragment();
    frag.appendChild(document.createTextNode(mainStr));
    if (subStr) {
      var sub = document.createElement("small");
      sub.className = "kv-sub";
      sub.textContent = subStr;
      frag.appendChild(sub);
    }
    el.replaceChildren(frag);
  }

  // puc_stat = "calls patched kprobe_ok poisoned src desc_off skipped reason"
  function ladderStateText(d, compact) {
    if (!d || d.HOOK_LOADED !== "1") return compact ? "未加载" : "模块未加载";
    var p = ((d.PUC_STAT) || "").split(/\s+/);
    if (p.length >= 8) {
      if (p[3] === "1") return compact ? "已停写 (需重置)" : "已停写（校验失败，需重置）";
      if (p[2] === "0") return compact ? "未注册" : "未注册（锚点解析失败）";
    }
    if (d.LADDER_HOOK === "1") return compact ? "生效中" : "内核生效中";
    if (d.CFG_LADDER_HOOK_ENABLE !== "0") return compact ? "待接管启用" : "已配置（待接管启用）";
    return "未启用";
  }

  function renderNotices(d) {
    var hasK = hasKsu();
    var isHt = d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1";
    var isBypass = d.CTL_PHASE === "bypass" || d.PLC_BYPASS === "1";
    var key = [
      hasK ? 1 : 0,
      d.MOD_DISABLED || "",
      d.HOOK_LOADED || "",
      d.LADDER_HOOK || "",
      d.FULL_HOOK || "",
      d.WARM_HOOK || "",
      d.CFG_FULL_HOOK_ENABLE || "",
      d.CFG_LADDER_HOOK_ENABLE || "",
      d.CTL_PHASE || "",
      d.HT_HOLD || "",
      d.PLC_BYPASS || "",
      d.ZW_PID || "",
      d.CFG_UFCS_ENABLE || "",
      d.CFG_VOOC_ENABLE || "",
      d.CFG_PPS_ENABLE || "",
      d.WIRED_ONLINE || "",
      d.CHARGE_TYPE || "",
      d.CFG_THERMAL_TARGET || "",
      d.CFG_ENGAGE_MAX_TEMP || "",
      d.CFG_ENGAGE_RESUME_TEMP || "",
      d.CFG_FAILSAFE_RECOVER_MV || ""
    ].join("|");
    if (key === lastNoticeKey) return;
    lastNoticeKey = key;

    var host = $("notices");
    if (!host) return;
    var frag = document.createDocumentFragment();
    function pushNotice(kind, text) { frag.appendChild(createNoticeEl(kind, text)); }
    if (!hasK) {
      pushNotice("warn", "当前处于浏览器预览或非 KernelSU 环境，无法执行 root 读取与控制操作。");
      host.replaceChildren(frag);
      return;
    }
    if (d.MOD_DISABLED === "1") {
      pushNotice("warn", "模块在 KernelSU 中处于禁用状态。");
    }
    var fastProtoOn = d.CFG_UFCS_ENABLE === "1" || d.CFG_PPS_ENABLE === "1";
    if (!isHt && fastProtoOn) {
      if (d.HOOK_LOADED !== "1") {
        pushNotice("warn", "内核辅助模块未加载，WARM 50°C 扩展/满充票拦截/阶梯改写均不可用。");
      } else if (d.CFG_FULL_HOOK_ENABLE !== "1") {
        pushNotice("warn", "满充票拦截未开启（FULL_HOOK_ENABLE=0），PPS/UFCS 可能在 4500mV 附近误判满充而掉回 5V。");
      }
    }
    if (isHt) {
      var mxT = (num(d.CFG_ENGAGE_MAX_TEMP, 500) / 10).toFixed(1);
      var rsT = (num(d.CFG_ENGAGE_RESUME_TEMP, 480) / 10).toFixed(1);
      pushNotice("warn", "当前已触发高温退回（≥" + mxT + "°C），强控节点已清零且关闭内核钩子，完全交还原厂；降温至 " + rsT + "°C 以下自动恢复。");
    }
    if (isBypass) {
      pushNotice("warn", "检测到系统旁路充电（PLC）已开启，强控节点与内核钩子已自动释放交还原厂；关闭旁路供电后自动恢复接管。");
    }
    if (d.CTL_PHASE === "failsafe") {
      var recMv = num(d.CFG_FAILSAFE_RECOVER_MV, 4200);
      pushNotice("danger", "已触发 FAILSAFE 过压锁存保护（CHG_DISABLE=1），需单芯电压回落至 " + recMv + "mV 以下或物理拔线恢复。");
    }
    var protoConflict = d.WIRED_ONLINE === "1" && (
      (d.CHARGE_TYPE === "15" && d.CFG_UFCS_ENABLE === "0") ||
      (d.CHARGE_TYPE === "14" && d.CFG_VOOC_ENABLE === "0") ||
      (d.CHARGE_TYPE === "8"  && d.CFG_PPS_ENABLE === "0")
    );
    if (protoConflict) {
      var curProtoName = PROTO_MAP[d.CHARGE_TYPE] || ("type=" + d.CHARGE_TYPE);
      if (isHt) {
        pushNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前 " + curProtoName + "；高温退回原厂期间配置将在降温恢复后生效）。");
      } else {
        pushNotice("warn", "当前协议与配置不一致，需重新拔插生效（当前仍为 " + curProtoName + "）。");
      }
    }
    host.replaceChildren(frag);
  }

  function renderStatus(d) {
    d.CFG_UFCS_ENABLE = d.CFG_UFCS_ENABLE === "0" ? "0" : "1";
    d.CFG_VOOC_ENABLE = d.CFG_VOOC_ENABLE === "0" ? "0" : "1";
    d.CFG_PPS_ENABLE  = d.CFG_PPS_ENABLE  === "0" ? "0" : "1";
    d.CFG_TIMER_RESET_ENABLE = d.CFG_TIMER_RESET_ENABLE === "1" ? "1" : "0";
    d.CFG_FULL_HOOK_ENABLE   = d.CFG_FULL_HOOK_ENABLE   === "1" ? "1" : "0";
    d.CFG_LADDER_HOOK_ENABLE = d.CFG_LADDER_HOOK_ENABLE === "0" ? "0" : "1";
    d.CFG_SHELL_TEMP_INJECT  = d.CFG_SHELL_TEMP_INJECT  === "1" ? "1" : "0";
    d.CFG_BYPASS_FORCE_BUCK  = d.CFG_BYPASS_FORCE_BUCK  === "1" ? "1" : "0";
    // 保护在途乐观开关，防止 2.5s 轮询将刚拨动的开关闪回原色
    var prevStatus = state.status;
    if (prevStatus) {
      for (var pKey in pendingSwitches) {
        if (pendingSwitches.hasOwnProperty(pKey) && pendingSwitches[pKey] > 0 && prevStatus[pKey] !== undefined) {
          d[pKey] = prevStatus[pKey];
        }
      }
    }
    var isHt = d.CTL_PHASE === "high_temp" || d.HT_HOLD === "1";
    var isBypass = d.CTL_PHASE === "bypass" || d.PLC_BYPASS === "1";

    state.status = d;
    if ($("modelText") && d.DEVICE_MODEL) $("modelText").textContent = d.DEVICE_MODEL;
    $("verText").textContent = d.MOD_VERSION || "—";
    if ($("diagDeviceSub")) {
      var parts = [];
      if (d.KMI_KEY && d.KMI_KEY !== "unknown") parts.push(d.KMI_KEY);
      if (d.PROFILE_MATCH) parts.push(d.PROFILE_MATCH);
      if (d.CELL_SERIES === "1" || d.CELL_SERIES === "2") parts.push(d.CELL_SERIES + "S");
      $("diagDeviceSub").textContent = parts.length ? parts.join(" · ") : "Rust 守护进程与 kprobe 拦截计数";
    }

    var ph = PHASE_MAP[d.CTL_PHASE] || { text: d.CTL_PHASE || "未知", cls: "offline" };
    var pill = $("phasePill");
    pill.className = "status-pill " + (ph.cls || "");
    $("phaseText").textContent = ph.text;

    renderNotices(d);

    var cellSeries = num(d.CELL_SERIES, 2);
    if (cellSeries !== 1 && cellSeries !== 2) cellSeries = 2;
    var rawIbat = num(d.IBAT_MA, 0);
    var packMw = num(d.PACK_MW, 0);
    var isDischarging = rawIbat > 0 && packMw > 0;
    var pwrW = (isDischarging && packMw >= 50 ? "-" : "") + (packMw / 1000).toFixed(1);
    $("heroPower").textContent = pwrW;
    $("heroKicker").textContent = d.WIRED_ONLINE === "1"
      ? (isDischarging ? (cellSeries + "S 实时包功率 · 净放电") : (cellSeries + "S 实时包功率"))
      : (isDischarging ? "未接入电源 · 电池待机放电" : "未接入电源 · 电池待机");

    var protoName = PROTO_MAP[d.CHARGE_TYPE] || ("type=" + d.CHARGE_TYPE);
    $("protoChip").textContent = "协议 " + protoName;
    $("socChip").textContent = "真实SOC " + (d.BATT_SOC || "—") + "%";
    var hookLoaded0 = d.HOOK_LOADED === "1";
    if (!hookLoaded0) {
      $("hookChip").textContent = "钩子 未加载";
    } else if (isHt) {
      $("hookChip").textContent = "钩子 高温退回";
    } else if (isBypass) {
      $("hookChip").textContent = "钩子 旁路让渡";
    } else {
      var activeHooks = [];
      if (d.WARM_HOOK === "1") activeHooks.push("WARM");
      if (d.LADDER_HOOK === "1") activeHooks.push("阶梯");
      if (d.FULL_HOOK === "1") activeHooks.push("满充(" + fullBlocked(d) + ")");
      if (d.PDO_HOOK === "1") activeHooks.push("PDO");
      if (activeHooks.length === 1 && d.WARM_HOOK === "1") {
        $("hookChip").textContent = "WARM 50°C";
      } else if (activeHooks.length > 0) {
        $("hookChip").textContent = "钩子 " + activeHooks.join("·");
      } else if (d.CFG_FULL_HOOK_ENABLE === "1" || d.CFG_LADDER_HOOK_ENABLE === "1") {
        $("hookChip").textContent = "钩子 待接管";
      } else {
        $("hookChip").textContent = "钩子 自动待机";
      }
    }

    var uiSoc = Math.max(0, Math.min(100, num(d.UI_SOC, 0)));
    $("socRing").style.setProperty("--soc", String(uiSoc));
    $("socRingVal").textContent = d.UI_SOC || "—";

    $("vbatVal").textContent = d.VBAT_MV || "—";
    $("ibatVal").textContent = d.IBAT_MA || "—";
    var bt = (num(d.BATT_TEMP, 0) / 10).toFixed(1);
    var st = (num(d.SHELL_TEMP, 0) / 10).toFixed(1);
    $("tempVal").textContent = bt + " / " + st;
    var adpW = (num(d.ADAPTER_POWER, 0) / 1000).toFixed(1);
    $("vbusVal").textContent = d.VBUS_MV || "—";
    $("vbusUnit").textContent = "mV · " + adpW + "W";

    var hasDynCeil = d.DYN_CEILING && num(d.DYN_CEILING, 0) > 0;
    var effCeil = hasDynCeil ? d.DYN_CEILING : "—";
    $("capVal").textContent = (d.DYN_CAP || "0") + " / " + effCeil;
    var trText = (d.TIMER_COUNT || "0") + "/" + valOr(d.CFG_TIMER_RESET_MAX, 8);
    $("targetVal").textContent = d.LAST_TARGET_MA || "0";
    $("targetUnit").textContent = "mA · TR " + trText;

    // 智能温控（闭环）状态
    $("curveCeilBadge").textContent = hasDynCeil ? ("当前温限 " + effCeil + " mA") : "当前温限 —";
    if ($("thermalTemp")) $("thermalTemp").textContent = bt;
    if ($("thermalTargetVal")) $("thermalTargetVal").textContent = (num(d.CFG_THERMAL_TARGET, 450) / 10).toFixed(1);
    if ($("thermalCeil")) $("thermalCeil").textContent = effCeil;
    var thermalActive = hasDynCeil || d.CTL_PHASE === "engaged" || d.CTL_PHASE === "cv_only" || d.CTL_PHASE === "hard_red" || d.CTL_PHASE === "emerg";
    var hasThermalPred = d.THERMAL_PRED !== undefined && d.THERMAL_PRED !== "" && isFinite(Number(d.THERMAL_PRED)) && (thermalActive || num(d.THERMAL_PRED, 0) !== 0);
    if ($("thermalPred")) $("thermalPred").textContent = hasThermalPred ? (num(d.THERMAL_PRED, 0) / 10).toFixed(1) : "—";

    // Tab 2 协议与实验策略开关（即时生效）
    var ufcsOn = d.CFG_UFCS_ENABLE === "1";
    var voocOn = d.CFG_VOOC_ENABLE === "1";
    var ppsOn  = d.CFG_PPS_ENABLE === "1";
    setSwitch("ufcsSwitch", ufcsOn);
    setSwitch("voocSwitch", voocOn);
    setSwitch("ppsSwitch", ppsOn);
    setSwitch("timerResetSwitch", d.CFG_TIMER_RESET_ENABLE === "1");
    var shInjOn = d.CFG_SHELL_TEMP_INJECT === "1";
    var shNodeOk = d.SHELL_INJECT_NODE_OK !== "0";
    setSwitch("shellInjectSwitch", shInjOn);
    if ($("shellInjectSwitch")) $("shellInjectSwitch").disabled = !shNodeOk;
    if ($("shellInjectPill")) {
      var shEl = $("shellInjectPill");
      shEl.className = "node-pill";
      if (!shNodeOk) {
        shEl.classList.add("offline");
        shEl.textContent = "节点不可用";
      } else if (d.SHELL_INJECT_ACTIVE === "1") {
        shEl.classList.add("ok");
        shEl.textContent = "注入中 " + (num(d.CFG_SHELL_TEMP_INJECT_VAL, 360) / 10).toFixed(1) + "°C";
      } else if (shInjOn && isHt) {
        shEl.classList.add("warn");
        shEl.textContent = "高温已还原";
      } else if (shInjOn && isBypass) {
        shEl.classList.add("warn");
        shEl.textContent = "旁路已还原";
      } else if (shInjOn) {
        shEl.classList.add("offline");
        shEl.textContent = "待插电启用";
      } else {
        shEl.classList.add("offline");
        shEl.textContent = "未启用";
      }
    }
    var bbOn = d.CFG_BYPASS_FORCE_BUCK === "1";
    var bbNodeOk = d.PLC_FORCE_BUCK_NODE_OK !== "0";
    setSwitch("bypassBuckSwitch", bbOn);
    if ($("bypassBuckSwitch")) $("bypassBuckSwitch").disabled = !bbNodeOk;
    if ($("bypassBuckPill")) {
      var bbEl = $("bypassBuckPill");
      bbEl.className = "node-pill";
      if (!bbNodeOk) {
        bbEl.classList.add("offline");
        bbEl.textContent = "节点不可用";
      } else if (d.PLC_FORCE_BUCK_ACTIVE === "1") {
        bbEl.classList.add("ok");
        bbEl.textContent = isBypass ? "旁路 Buck 生效" : "内核已就绪";
      } else if (bbOn && isHt) {
        bbEl.classList.add("warn");
        bbEl.textContent = "高温已还原";
      } else if (bbOn) {
        bbEl.classList.add("offline");
        bbEl.textContent = "待服务同步";
      } else {
        bbEl.classList.add("offline");
        bbEl.textContent = "未启用";
      }
    }
    $("ufcsSwitch").disabled = false;
    $("voocSwitch").disabled = false;
    $("ppsSwitch").disabled = false;
    updateProtoRowNodeState("ufcsNodePill", ufcsOn, d.UFCS_DIS_ACTIVE, d.UFCS_DIS_VAL, isHt);
    updateProtoRowNodeState("voocNodePill", voocOn, d.VOOC_DIS_ACTIVE, d.VOOC_DIS_VAL, isHt);
    updateProtoRowNodeState("ppsNodePill",  ppsOn,  d.PPS_DIS_ACTIVE,  d.PPS_DIS_VAL,  isHt);

    // Tab 2 内核钩子开关：绑定配置意图 + 独立徽标显示内核实时状态
    var hookLoaded = d.HOOK_LOADED === "1";
    var cfgLadderOn = d.CFG_LADDER_HOOK_ENABLE === "1";
    var cfgFullOn   = d.CFG_FULL_HOOK_ENABLE === "1";
    setSwitch("ladderSwitch", cfgLadderOn);
    setSwitch("fullHookSwitch", cfgFullOn);
    $("ladderSwitch").disabled = !hookLoaded;
    $("fullHookSwitch").disabled = !hookLoaded;
    if ($("ladderResetBtn")) $("ladderResetBtn").disabled = !hookLoaded;
    updateHookNodePill("ladderNodePill", cfgLadderOn, d.LADDER_HOOK === "1", hookLoaded, isHt);
    updateHookNodePill("fullHookNodePill", cfgFullOn, d.FULL_HOOK === "1", hookLoaded, isHt);
    updateWarmNodePill("warmNodePill", d, isHt);
    if ($("ladderResetHint")) $("ladderResetHint").textContent = ladderStateText(d, false);

    // Tab 1 服务状态 & 清节点按钮运行态禁用
    var svcUp = num(d.SVC_PID, 0) > 0;
    var zwUp = num(d.ZW_PID, 0) > 0;
    var cwUp = num(d.CW_PID, 0) > 0;
    $("svcSummary").textContent =
      (svcUp ? "守护运行中" : "守护未运行") + " · " +
      (zwUp ? "控制器接管线程活跃" : (cwUp ? "Netlink 等待插电" : "控制器空闲"));

    var clearBtn = $("clearNodesBtn");
    var clearHint = $("clearNodesHint");
    if (clearBtn) {
      clearBtn.disabled = zwUp;
      clearBtn.title = zwUp ? "充电中请先停止接管" : "";
    }
    if (clearHint) clearHint.hidden = !zwUp;

    // Tab 3 诊断指标（3 进程 + 电池 + 4 内核钩子 + 掉压保护）
    $("pidSvc").textContent = svcUp ? d.SVC_PID : "未运行";
    $("pidZw").textContent = zwUp ? d.ZW_PID : "未运行";
    $("pidCw").textContent = cwUp ? d.CW_PID : "空闲";

    var soh = String(d.BATT_SOH || "").trim();
    var hasRm = d.BATT_RM !== undefined && d.BATT_RM !== "" && isFinite(Number(d.BATT_RM)) && Number(d.BATT_RM) >= 0;
    var rm = hasRm ? Math.round(Number(d.BATT_RM)) : -1;
    var fcc = num(d.BATT_FCC, 0);
    var capText = fcc > 0 ? (rm >= 0 ? (rm + " / " + fcc + " mAh") : (fcc + " mAh")) : "";
    if (soh && soh !== "0") {
      renderKvTwoLine($("battSoh"), soh + "%", capText);
    } else {
      renderKvTwoLine($("battSoh"), capText || "—", "");
    }

    var ws = parseWarmStat(d);
    if (!hookLoaded) {
      renderKvTwoLine($("warmState"), "未加载", "");
    } else if (ws.valid && !ws.uOk && !ws.pOk) {
      renderKvTwoLine($("warmState"), "探针未注册", "见 dmesg");
    } else if (d.WARM_HOOK === "1") {
      var wMain = (ws.uAct || ws.pAct) ? "生效中 (50.0°C)" : "已开启 · 待捕获";
      var wSub = "";
      if (ws.uAct && ws.pAct) {
        wSub = "UFCS/PPS · 改写 " + ws.patched;
      } else if (ws.uAct) {
        wSub = "UFCS" + (ws.uOrig > 0 ? (" 原" + (ws.uOrig / 10).toFixed(1) + "°C") : "") + " · " + ws.patched + "次";
      } else if (ws.pAct) {
        wSub = "PPS" + (ws.pOrig > 0 ? (" 原" + (ws.pOrig / 10).toFixed(1) + "°C") : "") + " · " + ws.patched + "次";
      } else {
        wSub = (ws.uOk && ws.pOk ? "UFCS/PPS 就绪" : (ws.uOk ? "UFCS 就绪" : "PPS 就绪"));
      }
      renderKvTwoLine($("warmState"), wMain, wSub);
    } else {
      var wIdleMain = isHt ? "高温恢复原厂" : "待机 (原厂)";
      var origT = ws.uOrig || ws.pOrig;
      var wIdleSub = origT > 0
        ? ("原值 " + (origT / 10).toFixed(1) + "°C · 改写 " + ws.patched)
        : ((ws.uOk && ws.pOk ? "UFCS/PPS 就绪" : (ws.uOk ? "UFCS 就绪" : (ws.pOk ? "PPS 就绪" : "就绪"))) + (ws.patched > 0 ? (" · 改写 " + ws.patched) : ""));
      renderKvTwoLine($("warmState"), wIdleMain, wIdleSub);
    }

    var fs = parseFullStat(d);
    if (!hookLoaded) {
      renderKvTwoLine($("fullHookState"), "未加载", "");
    } else if (!fs.kprobeOk) {
      renderKvTwoLine($("fullHookState"), "未注册", "");
    } else {
      var fMain = d.FULL_HOOK === "1" ? "生效中" : (isHt ? "高温暂关" : (cfgFullOn ? "待接管启用" : "未启用"));
      renderKvTwoLine($("fullHookState"), fMain, "已拦截 " + fs.blocked + " 次");
    }

    renderKvTwoLine(
      $("ladderState"),
      ladderStateText(d, true),
      hookLoaded ? ("改写 " + (d.PUC_PATCHED || "0") + " · 跳过 " + (d.PUC_SKIPPED || "0")) : ""
    );

    if ($("pdoState")) {
      var pds = parsePdoStat(d);
      var isMtk = String(d.SOC_VENDOR || "").toLowerCase() === "mtk";
      if (!hookLoaded) {
        renderKvTwoLine($("pdoState"), "未加载", "");
      } else if (pds.valid && !pds.ok) {
        if (isMtk) {
          renderKvTwoLine($("pdoState"), "MTK 不适用", "非高通 ADSP");
        } else {
          renderKvTwoLine($("pdoState"), "探针未注册", "见 dmesg");
        }
      } else {
        var pMain = d.PDO_HOOK === "1" ? "生效中" : (isHt ? "高温暂关" : "待 UFCS 接管");
        renderKvTwoLine($("pdoState"), pMain, "命中 " + pds.hits + " · 自愈 " + pds.recovered);
      }
    }

    var dropCnt = num(d.DROP_COUNT, 0);
    var maxRe = num(d.CFG_MAX_REENGAGE, 3);
    var dropSub = d.CTL_PHASE === "drop_latched" ? "已熔断（降温/5min 恢复）"
      : (d.CTL_PHASE === "bus_drop" ? "掉 5V 释放中"
      : (dropCnt > 0 ? "已触发重接管保护" : (zwUp ? "本次会话正常" : "待机")));
    renderKvTwoLine($("dropState"), dropCnt + " / " + maxRe + " 次", dropSub);

    if (state.tab === "overview" && !state.csvLoaded && !state.csvLoading) {
      triggerLoadDiag(true);
    }

    var activeEl = document.activeElement;
    var editingTuning = !!(activeEl && activeEl.tagName === "INPUT" && $("tab-tuning") && $("tab-tuning").contains(activeEl));
    if (!state.dirty && !editingTuning) {
      fillTuningForm(d);
    }
  }

  function formatFieldValue(intVal, scale) {
    return scale === 10 ? (intVal / 10).toFixed(1) : String(intVal);
  }

  function fillTuningForm(d) {
    var baseline = {};
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      var confKey = f[0], inputId = f[1], scale = f[3], defVal = f[4];
      var intVal = Math.round(num(d["CFG_" + confKey], defVal));
      baseline[confKey] = intVal;
      var el = $(inputId);
      if (el) el.value = formatFieldValue(intVal, scale);
    }
    state.formBaseline = baseline;
    syncFsRecoverMax(baseline.WARN_ZONE);
    setDirty(false);
  }

  function restoreAllFieldsFromBaseline() {
    var base = state.formBaseline;
    if (!base) return;
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      var el = $(f[1]);
      if (el && base[f[0]] !== undefined) {
        el.value = formatFieldValue(base[f[0]], f[3]);
      }
    }
    syncFsRecoverMax(base.WARN_ZONE);
  }

  function syncBaselineFromPairs(pairs) {
    if (!pairs || !pairs.length) return;
    var kvMap = {};
    for (var i = 0; i < pairs.length; i++) {
      var eq = pairs[i].indexOf("=");
      if (eq > 0) kvMap[pairs[i].slice(0, eq)] = pairs[i].slice(eq + 1);
    }
    if (state.status) {
      for (var k in kvMap) {
        if (kvMap.hasOwnProperty(k)) state.status["CFG_" + k] = kvMap[k];
      }
    }
    if (!state.formBaseline) return;
    for (var j = 0; j < FORM_FIELDS.length; j++) {
      var f = FORM_FIELDS[j];
      var confKey = f[0];
      if (kvMap.hasOwnProperty(confKey)) {
        state.formBaseline[confKey] = Math.round(num(kvMap[confKey], f[4]));
      }
    }
    if (kvMap.hasOwnProperty("WARN_ZONE")) {
      syncFsRecoverMax(state.formBaseline.WARN_ZONE);
    }
  }

  function restoreHvFieldsFromBaseline() {
    var base = state.formBaseline;
    if (!base) return;
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      if (!f[5]) continue;
      var el = $(f[1]);
      if (el && base[f[0]] !== undefined) {
        el.value = formatFieldValue(base[f[0]], f[3]);
      }
    }
    syncFsRecoverMax(base.WARN_ZONE);
  }

  function isFormDirty() {
    var base = state.formBaseline;
    if (!base) return false;
    for (var i = 0; i < FORM_FIELDS.length; i++) {
      var f = FORM_FIELDS[i];
      if (f[5] && !state.hvUnlocked) continue;
      var el = $(f[1]);
      if (!el) continue;
      var raw = String(el.value || "").trim();
      if (!raw) return true;
      var n = Number(raw);
      if (!isFinite(n)) return true;
      var curInt = Math.round(n * f[3]);
      if (curInt !== base[f[0]]) return true;
    }
    return false;
  }

  function setDirty(on) {
    state.dirty = !!on;
    var bar = $("saveBar");
    if (bar) bar.classList.toggle("dirty", !!on);
    var toastEl = $("toast");
    if (toastEl) toastEl.classList.toggle("above-save", !!on);
    $("dirtyText").textContent = on ? "有未保存的参数更改" : "参数已同步";
    $("discardBtn").disabled = !on;
    $("saveConfBtn").disabled = !on;
  }

  async function loadStatus(force) {
    if (csvScrubbing) return;
    if (polling && !force) return;
    polling = true;
    var myStatusGen = ++statusGen;
    var startMutGen = mutationGen;
    try {
      var res = await execAsync(sh("status"));
      if (myStatusGen !== statusGen || startMutGen !== mutationGen) return;
      var kv = parseKV(res.out);
      if (isCmdOk(res, kv)) {
        renderStatus(kv);
      } else {
        $("phasePill").className = "status-pill offline";
        $("phaseText").textContent = hasKsu() ? "读取失败" : "预览模式";
        renderNotices({});
      }
    } finally {
      if (myStatusGen === statusGen) polling = false;
    }
  }

  async function applyConfPairs(pairs, opts) {
    opts = opts || {};
    if (!opts.quiet) setBusy(true);
    mutationGen++;
    try {
      var quotedPairs = [];
      for (var pi = 0; pi < pairs.length; pi++) {
        if (!/^[A-Z][A-Z0-9_]*=[0-9]+$/.test(pairs[pi])) {
          toast("无效的参数格式: " + pairs[pi]);
          if (opts.onRollback) opts.onRollback();
          return false;
        }
        quotedPairs.push("'" + pairs[pi] + "'");
      }
      var res = await execAsync(sh("set_conf " + quotedPairs.join(" ")));
      var kv = parseKV(res.out);
      if (isCmdOk(res, kv)) {
        syncBaselineFromPairs(pairs);
        // 收到 RESULT=ok 后立刻收起悬浮保存条，再在后台异步刷新状态
        if (!opts.keepDirty) setDirty(isFormDirty());
        if (kv.DEFERRED_HIGH_TEMP === "1") {
          toast("配置已保存；当前处于高温退回原厂状态，降温恢复后自动生效");
        } else if (kv.REPLUG_REQUIRED === "1") {
          toast("配置已保存，请物理重新拔插充电器使其生效");
        } else {
          toast("配置已应用并生效");
        }
        if (!opts.deferStatus && pendingMutationCount <= 1) {
          loadStatus(true);
        }
        return true;
      } else {
        toast(formatCmdError(res, kv, "保存失败"));
        if (opts.onRollback) opts.onRollback();
        if (!opts.deferStatus && opts.revertOnFail && pendingMutationCount <= 1) {
          loadStatus(true);
        }
        return false;
      }
    } finally {
      if (!opts.quiet) setBusy(false);
    }
  }

  function renderNodesFromLines(lines) {
    var host = $("nodesList");
    if (!host) return;
    var mmiVal = null;
    var favs = [];
    var effMap = {};
    for (var i = 0; i < lines.length; i++) {
      var line = lines[i];
      if (line.indexOf("MMI=") === 0) {
        mmiVal = line.slice(4);
      } else if (line.indexOf("FAV=") === 0) {
        var p = line.slice(4).split("|");
        favs.push({ name: p[0], fa: p[1], fv: p[2] });
      } else if (line.indexOf("EFF=") === 0) {
        var ep = line.slice(4).split("|");
        effMap[ep[0]] = ep[1] || "NA";
      }
    }

    var rows = [];
    if (mmiVal !== null) {
      rows.push({ name: "mmi_charging_enable", forced: mmiVal === "0", prefix: "当前 ", bold: mmiVal, suffix: "" });
    }
    for (var j = 0; j < favs.length; j++) {
      var n = favs[j];
      var eff = effMap[n.name] || "NA";
      rows.push({ name: n.name, forced: n.fa === "1", prefix: "force=", bold: n.fa + ":" + n.fv, suffix: " · eff=" + eff });
    }

    var subEl = $("nodesSubtitle");
    if (subEl && favs.length > 0) {
      subEl.textContent = favs.length + " 个核心强控节点实时状态";
    }

    if (!rows.length) {
      lastNodesKey = "";
      nodeRowRefs = [];
      var empty = document.createElement("div");
      empty.className = "empty-tip";
      empty.textContent = "未能读取节点信息";
      host.replaceChildren(empty);
      return;
    }

    var sigParts = [];
    for (var s = 0; s < rows.length; s++) {
      var r = rows[s];
      sigParts.push(r.name + "|" + (r.forced ? "1" : "0") + "|" + r.prefix + "|" + r.bold + "|" + r.suffix);
    }
    var sig = sigParts.join(";;");
    if (sig === lastNodesKey && nodeRowRefs.length === rows.length) return;
    lastNodesKey = sig;

    // 首次或行数变更时一次性原子替换；后续刷新就地更新文本，零高度坍缩与零滚动跳顶
    if (nodeRowRefs.length !== rows.length) {
      nodeRowRefs = [];
      var frag = document.createDocumentFragment();
      for (var k = 0; k < rows.length; k++) {
        var row = document.createElement("div");
        row.className = "node-item";
        var nEl = document.createElement("span");
        nEl.className = "node-name";
        var mEl = document.createElement("span");
        mEl.className = "node-meta";
        var pNode = document.createTextNode("");
        var bEl = document.createElement("b");
        var sNode = document.createTextNode("");
        mEl.appendChild(pNode);
        mEl.appendChild(bEl);
        mEl.appendChild(sNode);
        row.appendChild(nEl);
        row.appendChild(mEl);
        frag.appendChild(row);
        nodeRowRefs.push({ row: row, nEl: nEl, pNode: pNode, bEl: bEl, sNode: sNode });
      }
      host.replaceChildren(frag);
    }

    for (var m = 0; m < rows.length; m++) {
      var item = rows[m];
      var ref = nodeRowRefs[m];
      ref.row.className = "node-item" + (item.forced ? " forced" : "");
      ref.nEl.textContent = item.name;
      ref.pNode.nodeValue = item.prefix;
      ref.bEl.textContent = item.bold;
      ref.sNode.nodeValue = item.suffix;
    }
  }

  function resetCsvUiEmpty(msg) {
    csvLoadGen++;
    state.csvDetail = null;
    state.csvPoints = [];
    var statsHost = $("csvStats");
    if (statsHost) {
      var frag = document.createDocumentFragment();
      var placeholders = ["点数 —", "峰值功率 —", "峰值温度 —", "Reset —"];
      for (var i = 0; i < placeholders.length; i++) {
        var sp = document.createElement("span");
        sp.textContent = placeholders[i];
        frag.appendChild(sp);
      }
      statsHost.replaceChildren(frag);
    }
    if ($("csvSvg")) {
      var textEl = document.createElementNS("http://www.w3.org/2000/svg", "text");
      textEl.setAttribute("x", "170");
      textEl.setAttribute("y", "78");
      textEl.setAttribute("text-anchor", "middle");
      textEl.setAttribute("fill", "var(--mx-text-muted)");
      textEl.setAttribute("font-size", "12");
      textEl.textContent = msg || "暂无充电会话记录";
      $("csvSvg").replaceChildren(textEl);
    }
  }

  function updateCsvActionButtons(hasCsv) {
    if ($("exportCsvBtn")) $("exportCsvBtn").disabled = !hasCsv;
    if ($("deleteCsvBtn")) $("deleteCsvBtn").disabled = !hasCsv;
  }

  function renderCsvSelectFromLinesRaw(csvLines, key) {
    var sel = $("csvSelect");
    var prevVal = sel.value;
    if (key === lastCsvListKey && sel.options.length > 0) {
      updateCsvActionButtons(!!prevVal);
      return prevVal;
    }
    lastCsvListKey = key;

    var frag = document.createDocumentFragment();
    for (var j = 0; j < csvLines.length; j++) {
      var parts = csvLines[j].slice(4).split("|");
      var opt = document.createElement("option");
      opt.value = parts[0];
      opt.textContent = parts[0] + " (" + (parts[1] || 0) + " 行)";
      frag.appendChild(opt);
    }
    if (csvLines.length > 0) {
      sel.replaceChildren(frag);
      if (prevVal) {
        for (var k = 0; k < sel.options.length; k++) {
          if (sel.options[k].value === prevVal) { sel.value = prevVal; break; }
        }
      }
      updateCsvActionButtons(true);
      return sel.value;
    }
    var emptyOpt = document.createElement("option");
    emptyOpt.value = "";
    emptyOpt.textContent = "暂无充电 CSV 记录";
    sel.replaceChildren(emptyOpt);
    updateCsvActionButtons(false);
    resetCsvUiEmpty();
    return "";
  }

  function syncCsvSheet(csvLines, current) {
    var list = [], i;
    for (i = 0; i < csvLines.length; i++) list.push(csvLines[i].slice(4).split("|"));
    var box = $("csvOptions");
    if (box) {
      var frag = document.createDocumentFragment();
      for (i = 0; i < list.length; i++) {
        var nm = list[i][0], rows = list[i][1] || 0;
        var rowWrap = document.createElement("div");
        rowWrap.className = "mx-opt-row";
        var btn = document.createElement("button");
        btn.type = "button";
        btn.className = "mx-opt";
        btn.setAttribute("role", "option");
        btn.setAttribute("data-v", nm);
        btn.setAttribute("aria-selected", nm === current ? "true" : "false");
        btn.innerHTML = '<span class="mx-opt__check"><svg viewBox="0 0 26 26" aria-hidden="true">' +
          '<path d="M5.061 13.464 L10.725 18.943 L20.429 7.429" fill="none" stroke="currentColor" ' +
          'stroke-width="3.25" stroke-linecap="round" stroke-linejoin="round" pathLength="1"/></svg></span>' +
          '<span class="mx-opt__text"><span class="mx-opt__title"></span><span class="mx-opt__summary"></span></span>';
        btn.querySelector(".mx-opt__title").textContent = nm;
        btn.querySelector(".mx-opt__summary").textContent = rows + " 行";
        btn.addEventListener("click", function () {
          var v = this.getAttribute("data-v");
          var sel = $("csvSelect");
          if (sel) sel.value = v;
          markCsvSelected();
          closeCsvSheet();
          loadCsvData(v);
        });
        var delBtn = document.createElement("button");
        delBtn.type = "button";
        delBtn.className = "mx-opt__del";
        delBtn.setAttribute("data-del", nm);
        delBtn.setAttribute("aria-label", "删除 " + nm);
        delBtn.setAttribute("title", "删除此记录");
        delBtn.innerHTML = '<svg viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round" aria-hidden="true">' +
          '<polyline points="3 6 5 6 21 6"></polyline>' +
          '<path d="M19 6l-1 14a2 2 0 0 1-2 2H8a2 2 0 0 1-2-2L5 6"></path>' +
          '<path d="M10 11v6"></path><path d="M14 11v6"></path>' +
          '<path d="M9 6V4a1 1 0 0 1 1-1h4a1 1 0 0 1 1 1v2"></path></svg>';
        delBtn.addEventListener("click", function (ev) {
          ev.stopPropagation();
          var targetFile = this.getAttribute("data-del");
          requestDeleteCsv(targetFile);
        });
        rowWrap.appendChild(btn);
        rowWrap.appendChild(delBtn);
        frag.appendChild(rowWrap);
      }
      box.replaceChildren(frag);
    }
    var lbl = $("csvSelectValue");
    if (lbl) lbl.textContent = current || "—";
    var sm = $("csvSelectSummary");
    if (sm) {
      var cur = null;
      for (i = 0; i < list.length; i++) if (list[i][0] === current) cur = list[i];
      sm.textContent = cur ? (cur[1] || 0) + " 行 · 共 " + list.length + " 份会话" : "暂无充电会话记录";
    }
    return current || "";
  }

  function markCsvSelected() {
    var sel = $("csvSelect");
    var cur = sel ? sel.value : "";
    var box = $("csvOptions");
    if (!box) return;
    var opts = box.querySelectorAll(".mx-opt");
    for (var i = 0; i < opts.length; i++) {
      opts[i].setAttribute("aria-selected", opts[i].getAttribute("data-v") === cur ? "true" : "false");
    }
    if ($("csvSelectValue")) $("csvSelectValue").textContent = cur || "—";
  }

  function openCsvSheet() {
    if (csvSheetBusy) return;
    var layer = $("csvSheet");
    if (!layer || !$("csvOptions").children.length) { toast("暂无充电会话记录"); return; }
    var sheet = layer.querySelector(".mx-sheet");
    if (csvSheetTimer) { clearTimeout(csvSheetTimer); csvSheetTimer = null; }
    layer.classList.remove("is-open");
    sheet.classList.remove("is-in", "is-out");
    markCsvSelected();
    layer.hidden = false;
    $("csvSelectTrigger").setAttribute("aria-expanded", "true");
    syncScrollLock();
    var started = false;
    function startAnim() {
      if (started) return;
      started = true;
      layer.classList.add("is-open");
      sheet.classList.add("is-in");
      var cur = $("csvOptions").querySelector('[aria-selected="true"]');
      if (cur && cur.scrollIntoView) cur.scrollIntoView({ block: "center" });
    }
    requestAnimationFrame(function () { requestAnimationFrame(startAnim); });
    csvSheetTimer = setTimeout(startAnim, 32);
  }

  function closeCsvSheet() {
    var layer = $("csvSheet");
    if (!layer || layer.hidden || csvSheetBusy) return;
    csvSheetBusy = true;
    if (csvSheetTimer) { clearTimeout(csvSheetTimer); csvSheetTimer = null; }
    var sheet = layer.querySelector(".mx-sheet");
    sheet.classList.remove("is-in");
    sheet.classList.add("is-out");
    layer.classList.remove("is-open");
    setTimeout(function () {
      layer.hidden = true;
      sheet.classList.remove("is-out");
      if ($("csvSelectTrigger")) $("csvSelectTrigger").setAttribute("aria-expanded", "false");
      csvSheetBusy = false;
      syncScrollLock();
    }, 270);
  }

  function renderCsvSelectFromLines(lines) {
    var csvLines = [];
    for (var i = 0; i < lines.length; i++) {
      if (lines[i].indexOf("CSV=") === 0) csvLines.push(lines[i]);
    }
    var key = csvLines.join("\n");
    var sel = $("csvSelect");
    var unchanged = (key === lastCsvListKey && sel && sel.options.length > 0);
    var v = renderCsvSelectFromLinesRaw(csvLines, key);
    if (!unchanged) {
      syncCsvSheet(csvLines, v);
    } else {
      markCsvSelected();
    }
    return v;
  }

  async function loadDiag(includeCsvChart) {
    var res = await execAsync(sh("diag"));
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      if (hasKsu()) toast(formatCmdError(res, kv, "加载诊断信息失败"));
      return false;
    }
    var raw = String(res.out || "");
    var split = raw.split(/\r?\n---BEGIN---(?:\r?\n|$)/);
    var headLines = split[0].split(/\r?\n/);
    renderNodesFromLines(headLines);
    var firstCsv = renderCsvSelectFromLines(headLines);
    state.rawLogs = split.length > 1 ? split.slice(1).join("\n---BEGIN---\n") : "(暂无日志)";
    renderLogs();
    if (includeCsvChart && firstCsv) {
      await loadCsvData(firstCsv);
    }
    return true;
  }

  function triggerLoadDiag(includeCsvChart) {
    if (state.csvLoading) return;
    state.csvLoading = true;
    loadDiag(includeCsvChart).then(function (ok) {
      if (ok && includeCsvChart) state.csvLoaded = true;
      state.csvLoading = false;
    }, function () {
      state.csvLoading = false;
    });
  }

  async function loadNodes() {
    var res = await execAsync(sh("nodes"));
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      if (hasKsu()) toast(formatCmdError(res, kv, "读取节点失败"));
      return false;
    }
    renderNodesFromLines(String(res.out || "").split(/\r?\n/));
    return true;
  }

  async function loadLogs() {
    var res = await execAsync(sh("logs 120"));
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      if (hasKsu()) toast(formatCmdError(res, kv, "读取日志失败"));
      return false;
    }
    state.rawLogs = kv._BODY || "(暂无日志)";
    renderLogs();
    return true;
  }

  function renderLogs() {
    var lines = String(state.rawLogs || "").split(/\r?\n/);
    var f = state.logFilter;
    var filtered = [];
    for (var i = 0; i < lines.length; i++) {
      var l = lines[i];
      if (!l) continue;
      if (f === "events") {
        if (/ENGAGE|RE-ENGAGE|CAP |CV_ONLY|CV_UNLATCH|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD|HIGH_TEMP_RESUME|TIMER_RESET|TERMINATE|DONE_FULL_RESUME|WARM_HOOK|FULL_HOOK|LADDER_HOOK|LADDER_MV|PDO_HOOK|PLC_BYPASS|PLC_RESUME|SHELL_INJECT|BYPASS_FORCE_BUCK|BUS_DROP|DROP_RESET|DROP_DECAY|FAILSAFE|HARD_RED|EMERG|PROTO_SWITCH|PROTO_LOST|UFCS_ENABLE|VOOC_ENABLE|PPS_ENABLE|ALL_PROTOCOLS_DISABLED|STOP_AND_CLEAR|CONTROLLER_PANIC|start /.test(l)) filtered.push(l);
      } else if (f === "warn") {
        if (/FAILSAFE|HARD_RED|EMERG|BUS_DROP|DROP_GATE|drop limit|HIGH_TEMP_RELEASE|HIGH_TEMP_HOLD|HIGH_TEMP_BOOT_HOLD|LADDER_HOOK_DEAD|ALL_PROTOCOLS_DISABLED|STOP_AND_CLEAR|CONTROLLER_PANIC|PANIC|FAIL|ERROR|MISSING|REPLUG|RELEASE_ALL|CLEANUP|PROTO_LOST/.test(l)) filtered.push(l);
      } else {
        filtered.push(l);
      }
    }
    $("logPre").textContent = filtered.length ? filtered.join("\n") : "(当前过滤条件下无日志)";
  }

  function pad2(n) {
    return n < 10 ? "0" + n : String(n);
  }

  function fmtClock(tsSec, withDate) {
    var t = Number(tsSec);
    if (!isFinite(t) || t <= 0) return "—";
    if (t < 1000000000) return fmtDuration(Math.round(t));
    var d = new Date(t * 1000);
    if (isNaN(d.getTime())) return "—";
    var hm = pad2(d.getHours()) + ":" + pad2(d.getMinutes()) + ":" + pad2(d.getSeconds());
    return withDate ? (pad2(d.getMonth() + 1) + "-" + pad2(d.getDate()) + " " + hm) : hm;
  }

  function fmtDuration(sec) {
    var s = Math.max(0, Math.round(Number(sec) || 0));
    var h = Math.floor(s / 3600);
    var m = Math.floor((s % 3600) / 60);
    var r = s % 60;
    if (h > 0) return h + "h " + pad2(m) + "m";
    if (m > 0) return m + "m " + pad2(r) + "s";
    return r + "s";
  }

  function parseCsvPoints(rows, cellSeries) {
    var series = (cellSeries === 1 || cellSeries === 2)
      ? cellSeries
      : ((state.status && num(state.status.CELL_SERIES, 2) === 1) ? 1 : 2);
    var out = [];
    for (var i = 0; i < rows.length; i++) {
      var c = rows[i].split(",");
      var s0 = String(c[0] || "").trim(), s1 = String(c[1] || "").trim(), s2 = String(c[2] || "").trim();
      if (!/^[0-9]+(\.[0-9]+)?$/.test(s0) || !/^[0-9]+$/.test(s1) || !/^[0-9]+$/.test(s2)) continue;
      if (Number(s2) <= 0) continue;
      var vb = num(c[2], 0);
      var ib = Math.abs(num(c[3], 0));
      out.push({
        ts: num(c[0], 0),
        soc: num(c[1], 0),
        vbat: vb,
        ibat: ib,
        temp: num(c[4], 0) / 10,
        vbus: num(c[5], 0),
        chgtype: String(c[6] || "").trim(),
        target: num(c[7], 0),
        note: c.length > 8 ? c.slice(8).join(",").trim() : "",
        power: (series * vb * ib) / 1000000
      });
    }
    return out;
  }

  function getSeriesVal(pt, key) {
    if (key === "power") return pt.power;
    if (key === "current") return pt.ibat;
    if (key === "temp") return pt.temp;
    if (key === "soc") return pt.soc;
    return pt.vbat / 1000;
  }

  function createKvCell(label, valueText, subText) {
    var cell = document.createElement("div");
    cell.className = "kv-cell";
    var sp = document.createElement("span");
    sp.textContent = label;
    var b = document.createElement("b");
    b.textContent = valueText;
    cell.appendChild(sp);
    cell.appendChild(b);
    if (subText) {
      var sm = document.createElement("small");
      sm.textContent = subText;
      cell.appendChild(sm);
    }
    return cell;
  }

  function renderCsvDetailKpis(kv, points) {
    var grid = $("csvDetailGrid");
    if (!grid) return;
    var proto = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var durS = num(kv.DURATION_S, 0);
    var startSoc = num(kv.START_SOC, points.length ? points[0].soc : 0);
    var endSoc = num(kv.END_SOC, points.length ? points[points.length - 1].soc : 0);
    var dSoc = endSoc - startSoc;
    var ah = num(kv.CHARGE_AH, 0).toFixed(3);
    var wh = num(kv.CHARGE_WH, 0).toFixed(2);
    var minV = (num(kv.MIN_VBAT_MV, 0) / 1000).toFixed(3);
    var maxV = (num(kv.MAX_VBAT_MV, 0) / 1000).toFixed(3);
    var peakVbus = (num(kv.PEAK_VBUS_MV, 0) / 1000).toFixed(1);
    var fccRaw = kv.EST_FCC_AH || "NA";
    var fccVal = fccRaw !== "NA" ? ("~" + fccRaw + " Ah") : "不足以估算";
    var cvSocRaw = kv.CV_ONLY_SOC || "NA";
    var cvText = cvSocRaw !== "NA" ? (cvSocRaw + "% 触发") : "未触发";
    var badRows = num(kv.BAD_ROWS, 0);

    var frag = document.createDocumentFragment();
    frag.appendChild(createKvCell("充电耗时 · 协议", fmtDuration(durS) + " · " + proto, "有效样本 " + valOr(kv.ROWS, points.length) + " 点"));
    frag.appendChild(createKvCell("SOC 变化", startSoc + "% → " + endSoc + "%", "净充入 " + (dSoc >= 0 ? "+" : "") + dSoc + "%"));
    frag.appendChild(createKvCell("估算充入电量", ah + " Ah", wh + " Wh (梯形积分)"));
    frag.appendChild(createKvCell("峰值功率 / 电流", valOr(kv.PEAK_W, "0.0") + " W · " + valOr(kv.PEAK_MA, "0") + " mA", "最低 " + valOr(kv.MIN_W, "0.0") + " W · " + valOr(kv.MIN_MA, "0") + " mA"));
    frag.appendChild(createKvCell("温区与电压区间", valOr(kv.MIN_T, "0.0") + "~" + valOr(kv.PEAK_T, "0.0") + " °C", minV + "~" + maxV + "V · VBUS≤" + peakVbus + "V"));
    frag.appendChild(createKvCell("等效容量与事件", fccVal, "保护 " + valOr(kv.PROTECT_HITS, 0) + " · TR " + valOr(kv.TIMER_DONE, 0) + " · CV " + cvText + (badRows > 0 ? " · 坏行 " + badRows + " 已跳过" : "")));
    grid.replaceChildren(frag);
  }

  function niceCeil(v, steps) {
    for (var i = 0; i < steps.length; i++) { if (v <= steps[i]) return steps[i]; }
    var m = steps[steps.length - 1];
    return Math.ceil(v / m) * m;
  }

  // 多量纲策略：左轴为整包功率(W，按 1S/2S 拓扑计算)；其余指标归一化显示（电流 0~峰值档、温度 20℃ 档、SOC 0~100%、单芯电压 2.8~5.0V）
  function buildScrubOverlay(svg) {
    var g = document.createElementNS("http://www.w3.org/2000/svg", "g");
    g.setAttribute("id", "csvScrubGroup");
    var line = document.createElementNS("http://www.w3.org/2000/svg", "line");
    line.setAttribute("stroke", "var(--mx-text-muted)");
    line.setAttribute("stroke-width", "1.2");
    line.setAttribute("stroke-dasharray", "3 2");
    line.style.display = "none";
    g.appendChild(line);
    var dots = {};
    for (var i = 0; i < CSV_SERIES_META.length; i++) {
      var k = CSV_SERIES_META[i].key;
      var cir = document.createElementNS("http://www.w3.org/2000/svg", "circle");
      cir.setAttribute("r", "3.6");
      cir.setAttribute("fill", CSV_SERIES_META[i].color);
      cir.setAttribute("stroke", "var(--mx-surface)");
      cir.setAttribute("stroke-width", "1.5");
      cir.style.display = "none";
      g.appendChild(cir);
      dots[k] = cir;
    }
    svg.appendChild(g);
    csvScrubEls = { g: g, line: line, dots: dots };
  }

  function syncSeriesChipsUi() {
    var bar = $("csvSeriesBar");
    if (!bar) return;
    var btns = bar.querySelectorAll(".series-chip");
    for (var i = 0; i < btns.length; i++) {
      var k = btns[i].getAttribute("data-series");
      btns[i].classList.toggle("active", !!state.csvSeries[k]);
    }
  }

  function buildReadoutDom() {
    var box = $("csvDetailReadout");
    if (!box) return;
    var frag = document.createDocumentFragment();
    var top = document.createElement("div");
    top.className = "readout-top";
    var timeEl = document.createElement("span");
    var noteEl = document.createElement("span");
    noteEl.className = "readout-note";
    noteEl.hidden = true;
    top.appendChild(timeEl);
    top.appendChild(noteEl);
    var metrics = document.createElement("div");
    metrics.className = "readout-metrics";
    var vals = {};
    var spec = [["power", "功率(包)", "W"], ["ibat", "电流", "mA"], ["vbat", "单芯电压", "V"], ["temp", "温度", "°C"], ["vbus", "VBUS", "V"], ["target", "目标电流", "mA"]];
    for (var i = 0; i < spec.length; i++) {
      var wrap = document.createElement("span");
      var em = document.createElement("span");
      em.className = "ro-k";
      em.textContent = spec[i][1] + " ";
      var b = document.createElement("b");
      wrap.appendChild(em);
      wrap.appendChild(b);
      metrics.appendChild(wrap);
      vals[spec[i][0]] = b;
    }
    frag.appendChild(top);
    frag.appendChild(metrics);
    box.replaceChildren(frag);
    csvReadoutEls = { box: box, timeEl: timeEl, noteEl: noteEl, vals: vals };
  }

  // 温度轴按 20℃ 档位吸附，避免小幅温升被拉满整个高度
  function tempBucketDomain(points) {
    var lo = Infinity, hi = -Infinity;
    for (var i = 0; i < points.length; i++) {
      var v = points[i].temp;
      if (v < lo) lo = v;
      if (v > hi) hi = v;
    }
    if (!isFinite(lo) || !isFinite(hi)) return { lo: 20, hi: 60 };
    var a2 = Math.floor(lo / 20) * 20, b2 = Math.ceil(hi / 20) * 20;
    if (b2 - a2 < 20) b2 = a2 + 20;
    return { lo: a2, hi: b2 };
  }

  function renderCsvDetailChart() {
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var detail = state.csvDetail;
    var points = detail ? detail.points : [];
    var kv = detail ? detail.kv : {};
    if (!points.length) {
      csvDetailPlot = null;
      csvScrubEls = null;
      svg.innerHTML = '<text x="180" y="102" text-anchor="middle" fill="var(--mx-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      updateCsvScrubVisual();
      return;
    }
    var active = [];
    for (var si = 0; si < CSV_SERIES_META.length; si++) {
      if (state.csvSeries[CSV_SERIES_META[si].key]) active.push(CSV_SERIES_META[si]);
    }
    if (!active.length) active.push(CSV_SERIES_META[0]);

    var W = 360, H = 198, padL = 21, padR = 10, padT = 27, padB = 20;
    var plotW = W - padL - padR, plotH = H - padT - padB;

    var maxP = 0, maxI = 0;
    for (var k = 0; k < points.length; k++) {
      if (points[k].power > maxP) maxP = points[k].power;
      if (points[k].ibat > maxI) maxI = points[k].ibat;
    }
    maxP = Math.max(maxP, num(kv.PEAK_W, 0));
    var axP = niceCeil(maxP * 1.06, [20, 30, 40, 60, 80, 100, 120, 140, 160, 200]);
    // SOC 固定 0~100%、单芯电压固定 2.8~5.0V、温度按 20℃ 档位、电流 0~niceCeil(峰值)
    var domains = {
      temp: tempBucketDomain(points),
      soc: { lo: 0, hi: 100 },
      vbat: { lo: 2.8, hi: 5.0 },
      current: { lo: 0, hi: niceCeil(Math.max(1000, maxI * 1.05), [2000, 4000, 6000, 8000, 10000, 12000, 14000]) }
    };

    var t0 = points[0].ts, t1 = points[points.length - 1].ts;
    var useTs = points.length > 1 && t1 > t0 && t0 > 0;
    var px = [], ysArr = {};
    for (var aj = 0; aj < active.length; aj++) ysArr[active[aj].key] = [];
    for (var p2 = 0; p2 < points.length; p2++) {
      var pt = points[p2];
      var rx = points.length === 1 ? 0.5 : (useTs ? ((pt.ts - t0) / (t1 - t0)) : (p2 / (points.length - 1)));
      rx = Math.max(0, Math.min(1, rx));
      var x = padL + rx * plotW;
      px.push(x);
      for (var aj2 = 0; aj2 < active.length; aj2++) {
        var mm = active[aj2], val, ry;
        if (mm.key === "power") { val = pt.power; ry = val / axP; }
        else { var d = domains[mm.key] || { lo: 0, hi: 1 }; val = getSeriesVal(pt, mm.key); ry = (val - d.lo) / (d.hi - d.lo || 1); }
        ry = Math.max(0, Math.min(1, ry));
        // 功率用整轴；其余系列在绘图区上方 92% 高度内展开（底部留 8% 缓冲）
        var yy2 = (mm.key === "power") ? (H - padB - ry * plotH) : (padT + (1 - ry) * plotH * 0.92);
        ysArr[mm.key].push(yy2);
      }
    }
    csvDetailPlot = { W: W, H: H, padL: padL, padR: padR, padT: padT, padB: padB, active: active, px: px, ys: ysArr, rect: null };

    var html = [];
    for (var g2 = 0; g2 <= 4; g2++) {
      var gy = padT + (g2 / 4) * plotH;
      html.push('<line x1="' + padL + '" y1="' + gy.toFixed(1) + '" x2="' + (W - padR) + '" y2="' + gy.toFixed(1) + '" stroke="var(--mx-border)" stroke-width="1"/>');
    }
    if (state.csvSeries.power) {
      for (var gl = 0; gl <= 4; gl++) {
        var lv = axP * (4 - gl) / 4;
        html.push('<text x="' + (padL - 4) + '" y="' + (padT + (gl / 4) * plotH + 3).toFixed(1) + '" text-anchor="end" fill="var(--mx-text-muted)" font-size="9">' + Math.round(lv) + '</text>');
      }
      html.push('<text x="2" y="9" text-anchor="start" fill="var(--mx-text-muted)" font-size="9" font-weight="600">功率 W</text>');
    }

    // 后端已按极值+事件保真降采样（<=160 点），前端直接全量绘制
    for (var ci = 0; ci < active.length; ci++) {
      var m2 = active[ci];
      var buf = [];
      for (var ii = 0; ii < points.length; ii++) {
        buf.push(px[ii].toFixed(1) + "," + ysArr[m2.key][ii].toFixed(1));
      }
      html.push('<polyline fill="none" stroke="' + m2.color + '" stroke-width="' + (m2.key === "power" ? 1.6 : 1.1) + '" stroke-linejoin="round" stroke-linecap="round" points="' + buf.join(" ") + '"/>');
    }

    // 各系列最高/最低点标注（带简易碰撞检测顺移，避免文字重叠）
    var placed = [];
    for (var ti = 0; ti < active.length; ti++) {
      var mm2 = active[ti];
      var hiIdx = -1, loIdx = -1, hiV = -Infinity, loV = Infinity;
      for (var qi = 0; qi < points.length; qi++) {
        var qv = getSeriesVal(points[qi], mm2.key);
        if (qv > hiV) { hiV = qv; hiIdx = qi; }
        if (qv < loV) { loV = qv; loIdx = qi; }
      }
      var tagAt = function (idx2, isMax) {
        if (idx2 < 0 || ysArr[mm2.key][idx2] === undefined) return;
        var yy = ysArr[mm2.key][idx2];
        var v = getSeriesVal(points[idx2], mm2.key);
        var txt = mm2.key === "power" ? v.toFixed(1) + "W"
          : mm2.key === "current" ? Math.round(v) + "mA"
          : mm2.key === "temp" ? v.toFixed(1) + "℃"
          : mm2.key === "soc" ? Math.round(v) + "%"
          : v.toFixed(3) + "V";
        html.push('<circle cx="' + px[idx2].toFixed(1) + '" cy="' + yy.toFixed(1) + '" r="2.4" fill="' + mm2.color + '"/>');
        var tx = Math.max(padL + 20, Math.min(W - padR - 18, px[idx2]));
        var topL = padT + 4, botL = H - padB + 2;
        var ty = isMax ? (yy - 5) : (yy + 9);
        for (var attempt = 0; attempt < 4; attempt++) {
          var clash = false;
          for (var qq = 0; qq < placed.length; qq++) {
            if (Math.abs(placed[qq].y - ty) < 8 && Math.abs(placed[qq].x - tx) < 46) { clash = true; break; }
          }
          if (!clash) break;
          ty += isMax ? -9 : 9;
        }
        if (ty > botL) ty = yy - 5;
        if (ty < topL) ty = yy + 9;
        ty = Math.max(topL, Math.min(botL, ty));
        placed.push({ x: tx, y: ty });
        html.push('<text x="' + tx.toFixed(1) + '" y="' + ty.toFixed(1) + '" text-anchor="middle" fill="' + mm2.color + '" font-size="8" font-weight="700">' + txt + '</text>');
      };
      tagAt(hiIdx, true);
      if (loIdx !== hiIdx) tagAt(loIdx, false);
    }

    var xShort = (t1 - t0) < 120;
    var fmtX = function (ts) { var s = fmtClock(ts, false); return xShort ? s : s.slice(0, 5); };
    html.push('<text x="' + padL + '" y="' + (H - 5) + '" text-anchor="start" fill="var(--mx-text-muted)" font-size="9.5">' + fmtX(t0) + '</text>');
    if (points.length > 2) {
      var midTs = useTs ? (t0 + (t1 - t0) * 0.5) : points[Math.floor(points.length / 2)].ts;
      html.push('<text x="' + (padL + plotW / 2).toFixed(1) + '" y="' + (H - 5) + '" text-anchor="middle" fill="var(--mx-text-muted)" font-size="9.5">' + fmtX(midTs) + '</text>');
    }
    html.push('<text x="' + (W - padR) + '" y="' + (H - 5) + '" text-anchor="end" fill="var(--mx-text-muted)" font-size="9.5">' + fmtX(t1) + '</text>');

    if ($("csvAxisNote")) {
      var parts = [];
      if (state.csvSeries.power) parts.push("左轴 功率(包) 0–" + axP + "W");
      if (state.csvSeries.current) parts.push("电流 0–" + Math.round(domains.current.hi) + "mA");
      if (state.csvSeries.temp) parts.push("温度 " + domains.temp.lo + "–" + domains.temp.hi + "℃ 档");
      if (state.csvSeries.soc) parts.push("SOC 0–100%");
      if (state.csvSeries.vbat) parts.push("电压 2.8–5.0V(单芯)");
      $("csvAxisNote").textContent = "显示口径：" + parts.join("　·　");
    }

    svg.innerHTML = html.join("");
    buildScrubOverlay(svg);
  }

  function updateCsvScrubVisual() {
    var els = csvScrubEls;
    if (!els) { renderCsvDetailReadout(); return; }
    var plot = csvDetailPlot;
    var idx = state.csvScrubIdx;
    if (!plot || idx === null || idx < 0 || idx >= plot.px.length) {
      els.line.style.display = "none";
      for (var dk in els.dots) if (els.dots.hasOwnProperty(dk)) els.dots[dk].style.display = "none";
      renderCsvDetailReadout();
      return;
    }
    var xv = plot.px[idx];
    els.line.setAttribute("x1", xv.toFixed(1));
    els.line.setAttribute("x2", xv.toFixed(1));
    els.line.setAttribute("y1", plot.padT);
    els.line.setAttribute("y2", plot.H - plot.padB);
    els.line.style.display = "";
    var act = {};
    for (var i = 0; i < plot.active.length; i++) act[plot.active[i].key] = 1;
    for (var k2 in els.dots) {
      if (!els.dots.hasOwnProperty(k2)) continue;
      if (act[k2] && plot.ys[k2] && plot.ys[k2][idx] !== undefined) {
        els.dots[k2].setAttribute("cx", xv.toFixed(1));
        els.dots[k2].setAttribute("cy", plot.ys[k2][idx].toFixed(1));
        els.dots[k2].style.display = "";
      } else {
        els.dots[k2].style.display = "none";
      }
    }
    renderCsvDetailReadout();
  }

  function friendlyNote(note) {
    var raw = String(note || "").trim();
    if (!raw) return "";
    var out = [];
    if (NOTE_EVENT_MAP[raw]) {
      return NOTE_EVENT_MAP[raw];
    }
    for (var k in NOTE_EVENT_MAP) {
      if (NOTE_EVENT_MAP.hasOwnProperty(k) && raw.indexOf(k) === 0 && (raw.length === k.length || /[\s:(]/.test(raw.charAt(k.length)))) {
        out.push(NOTE_EVENT_MAP[k]);
        break;
      }
    }
    var mAdj = /adj=(-?\d+)/.exec(raw);
    var mErr = /err=(-?\d+)/.exec(raw);
    if (mAdj) out.push("每拍调整 " + (Number(mAdj[1]) > 0 ? "+" : "") + mAdj[1] + "%");
    if (mErr) out.push("电压误差 " + mErr[1] + " mV");
    if (out.length) return out.join(" · ");
    return raw;
  }

  function renderCsvDetailReadout() {
    if (!csvReadoutEls) buildReadoutDom();
    var R = csvReadoutEls;
    if (!R) return;
    var detail = state.csvDetail;
    var idx = state.csvScrubIdx;
    if (!detail || !detail.points.length || idx === null || idx < 0 || idx >= detail.points.length) {
      R.box.classList.remove("active");
      R.timeEl.textContent = "触摸图表查看详细数据";
      R.noteEl.hidden = true;
      for (var z in R.vals) if (R.vals.hasOwnProperty(z)) R.vals[z].textContent = "—";
      return;
    }
    var pt = detail.points[idx];
    R.box.classList.add("active");
    R.timeEl.textContent = fmtClock(pt.ts, false) + " · SOC " + pt.soc + "% · " + (PROTO_MAP[pt.chgtype] || (pt.chgtype || "—"));
    if (pt._nf === undefined) pt._nf = friendlyNote(pt.note);
    R.noteEl.textContent = pt._nf;
    R.noteEl.hidden = !pt._nf;
    R.vals.power.textContent = pt.power.toFixed(1);
    R.vals.ibat.textContent = pt.ibat;
    R.vals.vbat.textContent = (pt.vbat / 1000).toFixed(3);
    R.vals.temp.textContent = pt.temp.toFixed(1);
    R.vals.vbus.textContent = (pt.vbus / 1000).toFixed(2);
    R.vals.target.textContent = pt.target;
  }

  function openCsvModal() {
    var detail = state.csvDetail;
    if (!detail) {
      toast("暂无可分析的 CSV 会话");
      return;
    }
    var kv = detail.kv || {};
    var proto = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var sClock = fmtClock(kv.START_TS, true);
    var eClock = fmtClock(kv.END_TS, false);
    $("csvModalKicker").textContent = "会话分析 · " + proto;
    $("csvModalTitle").textContent = (sClock !== "—" ? (sClock + " ~ " + eClock) : detail.file);
    $("csvModalSub").textContent = valOr(kv.ROWS, detail.points.length) + " 采样点 · 时长 " + fmtDuration(num(kv.DURATION_S, 0)) + " · " + detail.file;
    state.csvScrubIdx = null;
    syncSeriesChipsUi();
    renderCsvDetailKpis(kv, detail.points);
    try { renderCsvDetailChart(); } catch (e) { csvDetailPlot = null; }
    $("csvModalBackdrop").hidden = false;
    syncScrollLock();
  }

  function closeCsvModal() {
    var bd = $("csvModalBackdrop");
    if (bd) bd.hidden = true;
    csvScrubbing = false;
    scrubPending = false;
    if (csvDetailPlot) csvDetailPlot.rect = null;
    syncScrollLock();
  }

  function scrubCsvAtClientX(clientX) {
    if (!csvDetailPlot || !csvDetailPlot.px || !csvDetailPlot.px.length) return;
    var svg = $("csvDetailSvg");
    if (!svg) return;
    var rect = csvDetailPlot.rect;
    if (!rect || !rect.width) { rect = dSvgRect(svg); csvDetailPlot.rect = rect; }
    if (!rect.width) return;
    var svgX = ((clientX - rect.left) / rect.width) * csvDetailPlot.W;
    var bestIdx = 0;
    var bestDist = Infinity;
    var pxs = csvDetailPlot.px;
    for (var i = 0; i < pxs.length; i++) {
      var d = Math.abs(pxs[i] - svgX);
      if (d < bestDist) {
        bestDist = d;
        bestIdx = i;
      }
    }
    if (state.csvScrubIdx !== bestIdx) {
      state.csvScrubIdx = bestIdx;
      updateCsvScrubVisual();
    }
  }

  async function loadCsvData(filename) {
    if (!filename) return false;
    if (!isValidCsvName(filename)) {
      toast("无效的记录文件名");
      return false;
    }
    var myGen = ++csvLoadGen;
    var res = await execAsync(sh("csv_read '" + filename + "'"));
    if (myGen !== csvLoadGen) return false;
    var kv = parseKV(res.out);
    if (!isCmdOk(res, kv)) {
      resetCsvUiEmpty("读取充电记录失败");
      toast(formatCmdError(res, kv, "读取充电记录失败"));
      return false;
    }

    var protoLabel = PROTO_MAP[kv.PROTO] || (kv.PROTO || "—");
    var statsHost = $("csvStats");
    if (statsHost) {
      var statsFrag = document.createDocumentFragment();
      var statItems = [
        "点数 " + (kv.ROWS || 0),
        "峰值 " + (kv.PEAK_W || 0) + "W",
        "峰温 " + (kv.PEAK_T || 0) + "°C",
        protoLabel + " · TR " + (kv.TIMER_DONE || 0)
      ];
      for (var sIdx = 0; sIdx < statItems.length; sIdx++) {
        var sp = document.createElement("span");
        sp.textContent = statItems[sIdx];
        statsFrag.appendChild(sp);
      }
      statsHost.replaceChildren(statsFrag);
    }

    var rows = String(kv._BODY || "").trim().split(/\r?\n/).filter(Boolean);
    var points = parseCsvPoints(rows, num(kv.CELL_SERIES, 0));
    state.csvDetail = { file: filename, kv: kv, points: points };
    state.csvPoints = points;
    renderCsvChart(points);
    var modal = $("csvModalBackdrop");
    if (modal && !modal.hidden) {
      openCsvModal();
    }
    return true;
  }

  function requestDeleteCsv(filename) {
    if (state.busy) return;
    if (!filename || !isValidCsvName(filename)) {
      toast("暂无可删除的 CSV 记录");
      return;
    }
    openModal("删除充电记录", "确认永久删除 " + filename + "？此操作不可撤销。", function () {
      enqueueMutation(async function () {
        setBusy(true);
        try {
          var res = await execAsync(sh("csv_delete '" + filename + "'"));
          var kv = parseKV(res.out);
          if (!isCmdOk(res, kv)) {
            toast(formatCmdError(res, kv, "删除记录失败"));
            return;
          }
          var sel = $("csvSelect");
          var curSelected = (sel && sel.value) || (state.csvDetail ? state.csvDetail.file : "");
          var isCurrent = (filename === curSelected) || !!(state.csvDetail && state.csvDetail.file === filename);
          lastCsvListKey = null;
          if (isCurrent) {
            closeCsvModal();
            closeCsvSheet();
            if (sel) sel.value = "";
            resetCsvUiEmpty();
            updateCsvActionButtons(false);
            if ($("csvSelectValue")) $("csvSelectValue").textContent = "—";
            if ($("csvSelectSummary")) $("csvSelectSummary").textContent = "暂无充电会话记录";
            await loadDiag(true);
          } else {
            var ok = await loadDiag(false);
            if (ok) {
              var nowSel = sel ? sel.value : "";
              if (!nowSel) {
                closeCsvModal();
                closeCsvSheet();
              } else if (nowSel !== curSelected) {
                await loadCsvData(nowSel);
              }
            }
          }
          toast("已删除记录: " + filename);
        } finally {
          setBusy(false);
        }
      });
    });
  }

  function renderCsvChart(points) {
    var svg = $("csvSvg");
    if (!points.length) {
      svg.innerHTML = '<text x="170" y="78" text-anchor="middle" fill="var(--mx-text-muted)" font-size="12">该会话暂无有效采样点</text>';
      return;
    }
    var W = 340, H = 150, padL = 8, padR = 8, padT = 10, padB = 14;
    var pwrs = [], vbats = [], temps = [];
    for (var i = 0; i < points.length; i++) {
      pwrs.push(points[i].power);
      vbats.push(points[i].vbat / 1000);
      temps.push(points[i].temp);
    }
    var maxP = Math.max(10, Math.max.apply(null, pwrs) * 1.1);
    var minV = 3.2, maxV = 4.65;
    var minT = 20, maxT = 60;

    function mkLine(arr, lo, hi, color) {
      var pts = [];
      for (var j = 0; j < arr.length; j++) {
        var x = padL + (arr.length === 1 ? 0.5 : j / (arr.length - 1)) * (W - padL - padR);
        var ratio = (arr[j] - lo) / (hi - lo || 1);
        ratio = Math.max(0, Math.min(1, ratio));
        var y = H - padB - ratio * (H - padT - padB);
        pts.push(x.toFixed(1) + "," + y.toFixed(1));
      }
      return '<polyline points="' + pts.join(" ") + '" fill="none" stroke="' + color + '" stroke-width="2" stroke-linejoin="round" stroke-linecap="round"/>';
    }

    svg.innerHTML =
      '<line x1="' + padL + '" y1="' + (H - padB) + '" x2="' + (W - padR) + '" y2="' + (H - padB) + '" stroke="var(--mx-divider)" stroke-width="1"/>' +
      mkLine(vbats, minV, maxV, "var(--mx-green)") +
      mkLine(temps, minT, maxT, "var(--mx-amber)") +
      mkLine(pwrs, 0, maxP, "var(--mx-primary)");
  }

  var TAB_NAMES = ["overview", "tuning", "diag"];
  var TAB_ORDER = { overview: 0, tuning: 1, diag: 2 };
  var curIdx = 0, baseX = 0, slideTimer = 0, slideListener = null;

  function clearSlideWait() {
    if (slideTimer) { clearTimeout(slideTimer); slideTimer = 0; }
    if (slideListener) {
      var track = $("mxTrack");
      if (track) track.removeEventListener("transitionend", slideListener);
      slideListener = null;
    }
  }

  function afterSlide(fn) {
    clearSlideWait();
    var track = $("mxTrack");
    var done = false;
    function run(e) {
      if (e && e.target !== track) return;
      if (done) return;
      done = true;
      clearSlideWait();
      fn();
    }
    slideListener = run;
    if (track) track.addEventListener("transitionend", run);
    slideTimer = setTimeout(function () { run(); }, 460);
  }

  function applyTab(i) {
    i = Math.max(0, Math.min(TAB_NAMES.length - 1, i));
    curIdx = i;
    var tab = TAB_NAMES[i];
    var track = $("mxTrack"), wrapEl = $("mxSwipe");
    if (track) {
      baseX = -(i * (wrapEl ? wrapEl.clientWidth : 0));
      track.style.transform = "translate3d(" + baseX + "px,0,0)";
    }
    var panels = document.querySelectorAll(".tab-panel");
    for (var k = 0; k < panels.length; k++) {
      var on = k === i;
      panels[k].classList.toggle("active", on);
      if (on) { panels[k].removeAttribute("aria-hidden"); panels[k].removeAttribute("inert"); }
      else { panels[k].setAttribute("aria-hidden", "true"); panels[k].setAttribute("inert", ""); }
    }
    var navs = document.querySelectorAll(".nav-item");
    for (var j = 0; j < navs.length; j++) {
      navs[j].classList.toggle("active", navs[j].getAttribute("data-tab") === tab);
    }
    state.tab = tab;
    clearSlideWait();
    if (tab === "overview") {
      if (state.csvLoaded) {
        afterSlide(function () { try { renderCsvChart(state.csvPoints || []); } catch (e) {} });
      } else {
        afterSlide(function () { triggerLoadDiag(true); });
      }
    } else if (tab === "diag") {
      afterSlide(function () {
        if (state.tab !== "diag") return;
        if (state.csvLoaded) {
          loadNodes();
          loadLogs();
        } else {
          triggerLoadDiag(true);
        }
      });
    }
  }

  function switchTab(tab) {
    if (TAB_ORDER[tab] === undefined || state.tab === tab) return;
    applyTab(TAB_ORDER[tab]);
  }

  function recalcBase() {
    var track = $("mxTrack"), wrapEl = $("mxSwipe");
    if (!track || !wrapEl) return;
    baseX = -(curIdx * wrapEl.clientWidth);
    track.style.transform = "translate3d(" + baseX + "px,0,0)";
  }
  window.addEventListener("resize", recalcBase);

  function bindSwipe() {
    var wrap = $("mxSwipe"), track = $("mxTrack");
    if (!wrap || !track) return;
    var N = TAB_NAMES.length, sx = 0, sy = 0, dx = 0, axis = null, dragging = false, raf2 = 0;
    function paint() { raf2 = 0; track.style.transform = "translate3d(" + (baseX + dx) + "px,0,0)"; }
    function sched() { if (!raf2) raf2 = requestAnimationFrame(paint); }
    wrap.addEventListener("touchstart", function (e) {
      if (e.touches.length !== 1 || document.documentElement.classList.contains("modal-open")) return;
      sx = e.touches[0].clientX; sy = e.touches[0].clientY;
      dx = 0; axis = null; dragging = true;
      baseX = -(curIdx * (wrap.clientWidth || 0));
      if (raf2) { cancelAnimationFrame(raf2); raf2 = 0; }
    }, { passive: true });
    wrap.addEventListener("touchmove", function (e) {
      if (!dragging || e.touches.length !== 1) return;
      if (axis === "v") return;
      var mx = e.touches[0].clientX - sx, my = e.touches[0].clientY - sy;
      if (axis === null) {
        var amx = Math.abs(mx), amy = Math.abs(my);
        if (amy > 8 && amy >= amx) { axis = "v"; return; }
        if (amx <= 10 || amx <= amy * 1.15) return;
        axis = "h";
        track.classList.add("is-dragging");
      }
      if (e.cancelable) e.preventDefault();
      var d = mx;
      if ((curIdx === 0 && d > 0) || (curIdx === N - 1 && d < 0)) d /= 3;
      dx = d; sched();
    }, { passive: false });
    function end() {
      if (!dragging) return;
      var wasH = axis === "h";
      dragging = false; axis = null;
      if (raf2) { cancelAnimationFrame(raf2); raf2 = 0; }
      if (!wasH) return;
      track.classList.remove("is-dragging");
      var w = wrap.clientWidth || 0;
      var th = w ? Math.min(w * 0.22, 96) : 64;
      var next = curIdx;
      if (dx < -th && curIdx < N - 1) next = curIdx + 1;
      else if (dx > th && curIdx > 0) next = curIdx - 1;
      dx = 0;
      track.style.transform = "translate3d(" + baseX + "px,0,0)";
      if (next !== curIdx) applyTab(next);
    }
    wrap.addEventListener("touchend", end, { passive: true });
    wrap.addEventListener("touchcancel", end, { passive: true });
  }

  // Android WebView 对非 <a> 元素的 :active 不即时生效，补 is-pressed
  (function bindNavPress() {
    var items = document.querySelectorAll(".nav-item");
    for (var i = 0; i < items.length; i++) {
      (function (btn) {
        function on() { btn.classList.add("is-pressed"); }
        function off() { btn.classList.remove("is-pressed"); }
        btn.addEventListener("pointerdown", on, { passive: true });
        ["pointerup", "pointercancel", "pointerleave", "blur"].forEach(function (t) {
          btn.addEventListener(t, off, { passive: true });
        });
      })(items[i]);
    }
  })();

  function tryFullscreen() {
    try {
      if (document.fullscreenElement) return;
      var el = document.documentElement;
      if (!el.requestFullscreen) return;
      var pr = el.requestFullscreen({ navigationUI: "hide" });
      if (pr && pr.catch) pr.catch(function () {});
    } catch (e) {}
  }

  function initTheme() {
    var root = document.documentElement;
    var mq = window.matchMedia ? window.matchMedia("(prefers-color-scheme: dark)") : null;
    try {
      var saved = window.localStorage && window.localStorage.getItem("cvchg_theme");
      if (saved === "light" || saved === "dark") {
        root.setAttribute("data-theme", saved);
      }
    } catch (e) {}

    function isCurrentlyDark() {
      var attr = root.getAttribute("data-theme");
      if (attr === "dark") return true;
      if (attr === "light") return false;
      return !!(mq && mq.matches);
    }

    // 点一次直接按当前视觉明暗反转，并临时禁用过渡保证所有按钮与卡片同帧换色
    onEl("themeBtn", "click", function () {
      var next = isCurrentlyDark() ? "light" : "dark";
      root.classList.add("theme-switching");
      root.setAttribute("data-theme", next);
      void root.offsetHeight;
      root.classList.remove("theme-switching");
      try { window.localStorage && window.localStorage.setItem("cvchg_theme", next); } catch (e) {}
      toast(next === "dark" ? "已切换暗色主题" : "已切换亮色主题");
    });
  }

  function bindEvents() {
    // Tab 2 表单输入级事件委托：实时与 formBaseline 比对更新 dirty 状态
    (function bindDirtyDelegation() {
      var panel = $("tab-tuning");
      if (!panel) return;
      function syncDirty() { setDirty(isFormDirty()); }
      panel.addEventListener("input", syncDirty, true);
      panel.addEventListener("change", syncDirty, true);
    })();

    // 底部导航
    var navs = document.querySelectorAll(".nav-item");
    for (var i = 0; i < navs.length; i++) {
      navs[i].addEventListener("click", function () {
        switchTab(this.getAttribute("data-tab"));
      });
    }

    onEl("refreshBtn", "click", function () {
      if (state.busy) return;
      loadStatus(true);
      if (state.tab === "diag") loadDiag(true);
      toast("已刷新");
    });

    // Tab 2 开关统一乐观执行：0ms 在队列外立即翻色 + pendingSwitches 防轮询回写 + 队列清空时回读真实状态
    function submitSwitchToggle(switchId, cfgKey, pairs, prevVal, nextVal, onSuccess) {
      setSwitch(switchId, nextVal === "1");
      state.status[cfgKey] = nextVal;
      pendingSwitches[cfgKey] = (pendingSwitches[cfgKey] || 0) + 1;
      mutationGen++;
      enqueueMutation(async function () {
        var ok = false;
        try {
          ok = await applyConfPairs(pairs, {
            quiet: true,
            deferStatus: true,
            keepDirty: true,
            onRollback: function () {
              if ((pendingSwitches[cfgKey] || 0) <= 1) {
                if (state.status) state.status[cfgKey] = prevVal;
                setSwitch(switchId, prevVal === "1");
              }
            }
          });
          if (ok && onSuccess) onSuccess(nextVal);
        } finally {
          pendingSwitches[cfgKey] = Math.max(0, (pendingSwitches[cfgKey] || 1) - 1);
          if (pendingMutationCount <= 1) {
            loadStatus(true);
          }
        }
      });
    }

    // Tab 2 协议开关（0ms 乐观更新 + 跨键约束检查 + 串行落盘 + 失败回滚，与表单 dirty 隔离）
    function handleProtoSwitchClick(cfgKey, switchId) {
      if (!state.status) return;
      var curU = state.status.CFG_UFCS_ENABLE === "0" ? "0" : "1";
      var curV = state.status.CFG_VOOC_ENABLE === "0" ? "0" : "1";
      var curP = state.status.CFG_PPS_ENABLE === "0" ? "0" : "1";
      var prevVal = state.status[cfgKey] === "0" ? "0" : "1";
      var next = prevVal === "1" ? "0" : "1";

      var nextU = cfgKey === "CFG_UFCS_ENABLE" ? next : curU;
      var nextV = cfgKey === "CFG_VOOC_ENABLE" ? next : curV;
      var nextP = cfgKey === "CFG_PPS_ENABLE" ? next : curP;

      if (nextU === "0" && nextV === "0" && nextP === "0") {
        setSwitch(switchId, prevVal === "1");
        toast("至少保留一种快充协议，不能同时关闭 UFCS / VOOC / PPS");
        return;
      }

      var confKey = cfgKey.replace(/^CFG_/, "");
      submitSwitchToggle(switchId, cfgKey, [confKey + "=" + next], prevVal, next);
    }

    onEl("ufcsSwitch", "click", function () { handleProtoSwitchClick("CFG_UFCS_ENABLE", "ufcsSwitch"); });
    onEl("voocSwitch", "click", function () { handleProtoSwitchClick("CFG_VOOC_ENABLE", "voocSwitch"); });
    onEl("ppsSwitch", "click", function () { handleProtoSwitchClick("CFG_PPS_ENABLE", "ppsSwitch"); });

    onEl("timerResetSwitch", "click", function () {
      if (!state.status) return;
      var prevVal = state.status.CFG_TIMER_RESET_ENABLE === "1" ? "1" : "0";
      var next = prevVal === "1" ? "0" : "1";
      submitSwitchToggle("timerResetSwitch", "CFG_TIMER_RESET_ENABLE", ["TIMER_RESET_ENABLE=" + next], prevVal, next);
    });

    onEl("shellInjectSwitch", "click", function () {
      if (!state.status || state.status.SHELL_INJECT_NODE_OK === "0") return;
      var prevVal = state.status.CFG_SHELL_TEMP_INJECT === "1" ? "1" : "0";
      var next = prevVal === "1" ? "0" : "1";
      submitSwitchToggle("shellInjectSwitch", "CFG_SHELL_TEMP_INJECT", ["SHELL_TEMP_INJECT=" + next], prevVal, next);
    });

    onEl("bypassBuckSwitch", "click", function () {
      if (!state.status || state.status.PLC_FORCE_BUCK_NODE_OK === "0") return;
      var prevVal = state.status.CFG_BYPASS_FORCE_BUCK === "1" ? "1" : "0";
      var next = prevVal === "1" ? "0" : "1";
      submitSwitchToggle("bypassBuckSwitch", "CFG_BYPASS_FORCE_BUCK", ["BYPASS_FORCE_BUCK=" + next], prevVal, next);
    });

    // Tab 2 内核钩子配置开关：写 cvchg.conf，由运行中的 cvchg 控制器热同步，不直接裸写内核节点
    function enqueueHookToggle(switchId, cfgKey, confKey, extraPairs) {
      if (!state.status || state.status.HOOK_LOADED !== "1") return;
      var prevVal = state.status[cfgKey] === "1" ? "1" : "0";
      var nextVal = prevVal === "1" ? "0" : "1";
      var pairs = [confKey + "=" + nextVal];
      if (extraPairs && extraPairs.length) pairs = pairs.concat(extraPairs);
      submitSwitchToggle(switchId, cfgKey, pairs, prevVal, nextVal);
    }
    onEl("ladderSwitch", "click", function () {
      if (!state.status || state.status.HOOK_LOADED !== "1") return;
      var curOn = state.status.CFG_LADDER_HOOK_ENABLE === "1";
      var curPpsSp = num(state.status.CFG_PPS_SETPOINT, 4550);
      if (curOn && curPpsSp > 4490) {
        openModal(
          "关闭阶梯末档改写",
          "当前 PPS_SETPOINT 为 " + curPpsSp + "mV（>4490mV）。关闭阶梯钩子将同步把 PPS_SETPOINT 降至 4480mV 以避开三方 PPS 末档掉压门限，是否继续？",
          function () {
            if (!state.status || state.status.HOOK_LOADED !== "1") return;
            var prevVal = state.status.CFG_LADDER_HOOK_ENABLE === "1" ? "1" : "0";
            if (prevVal === "0") return;
            submitSwitchToggle(
              "ladderSwitch",
              "CFG_LADDER_HOOK_ENABLE",
              ["LADDER_HOOK_ENABLE=0", "PPS_SETPOINT=4480"],
              prevVal,
              "0",
              function () {
                if (state.formBaseline) state.formBaseline.PPS_SETPOINT = 4480;
                if (state.status) state.status.CFG_PPS_SETPOINT = "4480";
                if ($("inPpsSetpoint")) $("inPpsSetpoint").value = "4480";
                setDirty(isFormDirty());
              }
            );
          }
        );
        return;
      }
      enqueueHookToggle("ladderSwitch", "CFG_LADDER_HOOK_ENABLE", "LADDER_HOOK_ENABLE");
    });
    onEl("fullHookSwitch", "click", function () {
      enqueueHookToggle("fullHookSwitch", "CFG_FULL_HOOK_ENABLE", "FULL_HOOK_ENABLE");
    });

    onEl("ladderResetBtn", "click", function () {
      if (state.busy) return;
      enqueueMutation(async function () {
        setBusy(true);
        mutationGen++;
        try {
          var res = await execAsync(sh("set_hook reset 1"));
          var kv = parseKV(res.out);
          if (!isCmdOk(res, kv)) {
            toast(formatCmdError(res, kv, "重置阶梯钩子失败"));
            await loadStatus(true);
            return;
          }
          toast("已清除停写标记，拔插充电器后生效");
          await loadStatus(true);
        } finally { setBusy(false); }
      });
    });

    // Tab 1 服务与安全运维按钮
    onEl("restartSvcBtn", "click", function () {
      if (state.busy) return;
      openModal("重启控制服务", "将停止当前控制器并清理全部强控节点与内核钩子后重新拉起后台守护进程（cvchg service，已启动系统将立即重连监听）。是否继续？", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("restart_service"));
            var kv = parseKV(res.out);
            if (!isCmdOk(res, kv)) {
              toast(formatCmdError(res, kv, "重启控制服务失败"));
              return;
            }
            toast("服务已重启，正在重新接入监听");
            setTimeout(function () { loadStatus(true); }, 1500);
          } finally { setBusy(false); }
        });
      });
    });

    onEl("stopClearBtn", "click", function () {
      if (state.busy) return;
      openModal("停用控充并释放节点", "将停止所有后台服务、清零全部强控 votable 节点与内核钩子并恢复 mmi=1，立即退回原厂充电策略（不卸载模块）。", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("stop_and_clear"));
            var kv = parseKV(res.out);
            if (!isCmdOk(res, kv)) {
              toast(formatCmdError(res, kv, "停用控充失败"));
              await loadStatus(true);
              return;
            }
            toast("已停用控充并释放全部强控节点");
            await loadStatus(true);
          } finally { setBusy(false); }
        });
      });
    });

    onEl("clearNodesBtn", "click", function () {
      if (state.busy) return;
      if (state.status && num(state.status.ZW_PID, 0) > 0) {
        toast("充电中请先停止接管");
        return;
      }
      openModal("仅清强控节点 / MMI", "会清空 FV_MAX/CHG_DISABLE 等强制写入节点并释放控制（仅在非充电接管期可用），确定继续？", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("clear_forces"));
            var kv = parseKV(res.out);
            toast(isCmdOk(res, kv) ? "已清空强控节点" : formatCmdError(res, kv, "清理失败"));
          } finally {
            setBusy(false);
            await loadStatus(true);
          }
        });
      });
    });

    onEl("resetConfBtn", "click", function () {
      if (state.busy) return;
      openModal("恢复默认配置", "将把 cvchg.conf 重置为默认参数（智能温控 45.0°C + UFCS/VOOC/PPS 全开）。确认重置？", function () {
        enqueueMutation(async function () {
          setBusy(true);
          mutationGen++;
          try {
            var res = await execAsync(sh("reset_conf"));
            var kv = parseKV(res.out);
            if (!isCmdOk(res, kv)) {
              toast(formatCmdError(res, kv, "恢复默认配置失败"));
              await loadStatus(true);
              return;
            }
            setDirty(false);
            if (kv.DEFERRED_HIGH_TEMP === "1") {
              toast("已恢复默认配置；当前处于高温退回原厂状态，降温恢复后自动生效");
            } else if (kv.REPLUG_REQUIRED === "1") {
              toast("已恢复默认配置，请物理重新拔插充电器使其生效");
            } else {
              toast("已恢复默认配置");
            }
            await loadStatus(true);
          } finally { setBusy(false); }
        });
      });
    });

    onEl("inWarnZone", "input", function () {
      var w = Number(String(this.value || "").trim());
      if (isFinite(w) && w >= 4200 && w <= 4580) {
        syncFsRecoverMax(Math.round(w));
      }
    });

    onEl("discardBtn", "click", function () {
      restoreAllFieldsFromBaseline();
      setDirty(false);
      // 开关类改动即时生效，同步回填本地基线后再异步拉取后端真实状态校验
      loadStatus(true);
      toast("已撤销未保存修改（开关类改动已即时生效，不受撤销影响）");
    });

    // Tab 2 增量保存：先做完整前端范围与跨键预校验，再仅提交相对 formBaseline 变更的键
    onEl("saveConfBtn", "click", function () {
      if (!state.status || state.busy) return;
      var base = state.formBaseline || {};
      var vals = {};
      var pairs = [];

      for (var sIdx = 0; sIdx < FORM_FIELDS.length; sIdx++) {
        var f = FORM_FIELDS[sIdx];
        var key = f[0], inputId = f[1], label = f[2], scale = f[3], defVal = f[4], isHv = f[5];
        if (isHv && !state.hvUnlocked) {
          vals[key] = base[key] !== undefined ? base[key] : defVal;
          continue;
        }
        var val = readNumInput(inputId, label, scale);
        if (val === null) return;
        vals[key] = val;
        if (base[key] === undefined || val !== base[key]) {
          pairs.push(key + "=" + val);
        }
      }

      // 完整跨键预校验（与 src/rust/config.rs Config::validate 一致）
      if (vals.ENGAGE_RESUME_TEMP >= vals.ENGAGE_MAX_TEMP) {
        toast("恢复阈值 RESUME_TEMP 必须小于退回阈值 MAX_TEMP");
        return;
      }
      if (vals.WARN_ZONE >= vals.STOP_ZONE) {
        toast("慢升区 WARN_ZONE (" + vals.WARN_ZONE + "mV) 必须小于停升区 STOP_ZONE (" + vals.STOP_ZONE + "mV)");
        return;
      }
      if (vals.STOP_ZONE >= vals.SETPOINT) {
        toast("停升区 STOP_ZONE (" + vals.STOP_ZONE + "mV) 必须小于目标 SETPOINT (" + vals.SETPOINT + "mV)");
        return;
      }
      if (vals.SETPOINT >= vals.HARD_RED) {
        toast("目标 SETPOINT (" + vals.SETPOINT + "mV) 必须小于硬红线 HARD_RED (" + vals.HARD_RED + "mV)");
        return;
      }
      if (vals.HARD_RED >= vals.FAILSAFE) {
        toast("硬红线 HARD_RED (" + vals.HARD_RED + "mV) 必须小于锁存线 FAILSAFE (" + vals.FAILSAFE + "mV)");
        return;
      }
      if (vals.VOLT_MAX < vals.SETPOINT) {
        toast("急降阈值 VOLT_MAX (" + vals.VOLT_MAX + "mV) 不能小于目标 SETPOINT (" + vals.SETPOINT + "mV)");
        return;
      }
      if (vals.FV_TARGET < vals.SETPOINT) {
        toast("FV 节点上限 FV_TARGET (" + vals.FV_TARGET + "mV) 不能小于目标 SETPOINT (" + vals.SETPOINT + "mV)");
        return;
      }
      if (vals.FAILSAFE_RECOVER_MV > vals.WARN_ZONE) {
        toast("解锁电压 FAILSAFE_RECOVER_MV (" + vals.FAILSAFE_RECOVER_MV + "mV) 不能大于慢升区 WARN_ZONE (" + vals.WARN_ZONE + "mV)");
        return;
      }
      if (state.status.CFG_LADDER_HOOK_ENABLE === "0" && vals.PPS_SETPOINT > 4490) {
        toast("阶梯钩子关闭时 PPS_SETPOINT (" + vals.PPS_SETPOINT + "mV) 不能大于 4490mV");
        return;
      }

      if (pairs.length === 0) {
        setDirty(false);
        toast("没有需要保存的改动");
        return;
      }

      enqueueMutation(function () { return applyConfPairs(pairs); });
    });

    // 高压区解锁开关：关锁时仅还原高压字段回 formBaseline，保留非高压未保存改动
    onEl("unlockHvSwitch", "click", function () {
      if (state.hvUnlocked) {
        state.hvUnlocked = false;
        setSwitch("unlockHvSwitch", false);
        var hvInputs = $("hvFields").querySelectorAll("input");
        for (var i = 0; i < hvInputs.length; i++) hvInputs[i].disabled = true;
        restoreHvFieldsFromBaseline();
        var stillDirty = isFormDirty();
        setDirty(stillDirty);
        toast(stillDirty ? "已锁定高压参数并放弃高压改动（其他未保存改动已保留）" : "已锁定高压参数，未保存的高压改动已放弃");
        return;
      }
      openModal("解锁高压保护参数", "修改 SETPOINT / PPS_SETPOINT / HARD_RED / FAILSAFE 直接影响电芯过压保护边界，建议保持默认基线。确认解锁编辑？", function () {
        state.hvUnlocked = true;
        setSwitch("unlockHvSwitch", true);
        var hvInputs = $("hvFields").querySelectorAll("input");
        for (var i = 0; i < hvInputs.length; i++) hvInputs[i].disabled = false;
      });
    });

    // Tab 1 CSV 选择、详情分析、导出与删除
    onEl("csvSelect", "change", function () {
      loadCsvData(this.value);
    });
    onEl("csvSelectTrigger", "click", openCsvSheet);
    onEl("csvSelectTrigger", "keydown", function (e) {
      if (e.key === "Enter" || e.key === " ") { e.preventDefault(); openCsvSheet(); }
    });
    onEl("csvSheet", "click", function (e) {
      if (e.target.hasAttribute("data-close")) closeCsvSheet();
    });

    onEl("csvChartTrigger", "click", openCsvModal);
    onEl("csvChartTrigger", "keydown", function (e) {
      if (e.key === "Enter" || e.key === " ") {
        e.preventDefault();
        openCsvModal();
      }
    });
    onEl("csvModalClose", "click", closeCsvModal);
    onEl("csvModalDelete", "click", function () {
      var fn = state.csvDetail ? state.csvDetail.file : $("csvSelect").value;
      requestDeleteCsv(fn);
    });
    onEl("deleteCsvBtn", "click", function () {
      requestDeleteCsv($("csvSelect").value);
    });
    onEl("csvModalBackdrop", "click", function (e) {
      if (e.target === $("csvModalBackdrop")) closeCsvModal();
    });

    var seriesBtns = $("csvSeriesBar").querySelectorAll(".series-chip");
    for (var sbi = 0; sbi < seriesBtns.length; sbi++) {
      seriesBtns[sbi].addEventListener("click", function () {
        var sk = this.getAttribute("data-series");
        if (!sk) return;
        if (state.csvSeries[sk]) {
          var cnt = 0;
          for (var x = 0; x < CSV_SERIES_META.length; x++) {
            if (state.csvSeries[CSV_SERIES_META[x].key]) cnt++;
          }
          if (cnt <= 1) {
            toast("至少保留 1 条曲线");
            return;
          }
        }
        state.csvSeries[sk] = !state.csvSeries[sk];
        syncSeriesChipsUi();
        try { renderCsvDetailChart(); } catch (e2) { csvDetailPlot = null; }
        updateCsvScrubVisual();
      });
    }

    var dSvg = $("csvDetailSvg");
    function flushScrub() { scrubPending = false; scrubCsvAtClientX(scrubX); }
    dSvg.addEventListener("pointerdown", function (e) {
      csvScrubbing = true;
      if (csvDetailPlot) csvDetailPlot.rect = dSvgRect(dSvg);
      try { dSvg.setPointerCapture(e.pointerId); } catch (_err) {}
      scrubX = e.clientX;
      scrubPending = false;
      scrubCsvAtClientX(scrubX);
    });
    dSvg.addEventListener("pointermove", function (e) {
      if (!csvScrubbing) return;
      scrubX = e.clientX;
      if (scrubPending) return;
      scrubPending = true;
      requestAnimationFrame(flushScrub);
    });
    dSvg.addEventListener("pointerup", function () {
      csvScrubbing = false;
      if (scrubPending) flushScrub();
    });
    dSvg.addEventListener("pointercancel", function () { csvScrubbing = false; scrubPending = false; });
    onEl("csvDetailReadout", "click", function () {
      if (state.csvScrubIdx !== null) {
        state.csvScrubIdx = null;
        updateCsvScrubVisual();
      }
    });

    document.addEventListener("keydown", function (e) {
      if (e.key === "Escape") {
        // 按 z-index 从顶到底依次关闭：确认弹窗 -> 会话选择器 -> CSV 详情弹窗
        if (!$("modalBackdrop").hidden) { closeModal(); return; }
        if ($("csvSheet") && !$("csvSheet").hidden) { closeCsvSheet(); return; }
        if (!$("csvModalBackdrop").hidden) closeCsvModal();
      }
    });

    onEl("exportCsvBtn", "click", async function () {
      if (state.busy) return;
      var bn = $("csvSelect").value;
      if (!bn) { toast("暂无可导出的 CSV"); return; }
      if (!isValidCsvName(bn)) { toast("无效的记录文件名"); return; }
      setBusy(true);
      try {
        var res = await execAsync(sh("export csv '" + bn + "'"));
        var kv = parseKV(res.out);
        toast(isCmdOk(res, kv) ? ("已导出: " + kv.PATH) : formatCmdError(res, kv, "导出失败"));
      } finally { setBusy(false); }
    });

    // Tab 3 诊断与日志事件
    onEl("reloadNodesBtn", "click", async function () {
      if (await loadNodes()) toast("节点已刷新");
    });

    onEl("reloadLogBtn", "click", async function () {
      if (await loadLogs()) toast("日志已刷新");
    });

    onEl("exportLogBtn", "click", async function () {
      if (state.busy) return;
      setBusy(true);
      try {
        var res2 = await execAsync(sh("export log"));
        var kv2 = parseKV(res2.out);
        toast(isCmdOk(res2, kv2) ? ("已导出: " + kv2.PATH) : formatCmdError(res2, kv2, "导出失败"));
      } finally { setBusy(false); }
    });

    var fBtns = $("logFilters").querySelectorAll(".chip-btn");
    for (var fi = 0; fi < fBtns.length; fi++) {
      fBtns[fi].addEventListener("click", function () {
        for (var x = 0; x < fBtns.length; x++) fBtns[x].classList.remove("active");
        this.classList.add("active");
        state.logFilter = this.getAttribute("data-filter");
        renderLogs();
      });
    }

    // 确认弹窗事件（仅由 confirm 处理器调用一次 closeModal）
    onEl("modalCancel", "click", closeModal);
    onEl("modalBackdrop", "click", function (e) {
      if (e.target === $("modalBackdrop")) closeModal();
    });
    onEl("modalConfirm", "click", function () {
      var cb = modalCallback;
      closeModal();
      if (cb) {
        try { cb(); } catch (e) { console.error(e); }
      }
    });
  }

  document.addEventListener("pointerdown", function once() {
    document.removeEventListener("pointerdown", once);
    tryFullscreen();
  }, { passive: true });

  initTheme();
  bindEvents();
  bindSwipe();
  loadStatus(true).catch(function () {});
  setInterval(function () {
    if (!document.hidden) loadStatus(false);
  }, POLL_MS);
})();
