/*
 * TT Control, advanced sinusoidal control of multi-phase turntable motors
 * Created by Ashley Cox at The Blind Man's Workshop
 * https://theblindmansworkshop.com
 * No part of this code may be used or reproduced for commercial purposes without written permission and contractual agreement
 * All external libraries and frameworks are the property of their respective authors and governed by their respective licenses
 */

#include "web_interface.h"
#include "network_manager.h"
#include "settings.h"
#include "motor.h"
#include "waveform.h"
#include "hal.h"
#include "error_handler.h"
#include "amp_monitor.h"
#include "globals.h"
#include "system_monitor.h"
#include "speed_feedback.h"
#include "power_stage.h"
#include <LittleFS.h>
#include <math.h>
#include <vector>

WebInterface webInterface;

#if NETWORK_ENABLE
#include <lwip/ip.h>

// Keep response and request buffers small enough for Pico RAM while still supporting the large settings/backup JSON bodies used by the web app.
static const size_t WEB_RESPONSE_CHUNK_BYTES = 768;
static const size_t WEB_JSON_BODY_MAX_BYTES = 12 * 1024;
static const uint32_t WEB_BODY_TIMEOUT_MS = 150;
static const unsigned int WEB_REPLY_FLUSH_MS = 100;
static const uint32_t WEB_AUTH_SESSION_MS = 30UL * 60UL * 1000UL;
static const uint32_t WEB_AUTH_MAX_BACKOFF_MS = 60UL * 1000UL;
static const char* WEB_API_VERSION = "1";

static bool deadlinePending(uint32_t now, uint32_t deadline) {
    return deadline != 0 && (int32_t)(now - deadline) < 0;
}

// Main browser UI. It is stored as a raw string so the firmware can serve the app without LittleFS assets or a build step.
static const char INDEX_HTML[] = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>TT Control</title>
<style>
:root{color-scheme:light dark;--bg:#ecefeb;--panel:#fff;--panel2:#f5f7f4;--text:#17201c;--muted:#59645e;--line:#c6cec9;--accent:#1b665e;--accent-fill:#185e57;--accent-text:#fff;--good:#236c46;--good-text:#fff;--danger:#a52b24;--danger-text:#fff;--warn:#875900;--focus:#d47c00}
@media (prefers-color-scheme:dark){:root{--bg:#111613;--panel:#1a211d;--panel2:#222b25;--text:#f2f5f1;--muted:#b8c2bc;--line:#465249;--accent:#83d8cb;--accent-fill:#17635b;--accent-text:#fff;--good:#24744d;--good-text:#fff;--danger:#a83d35;--danger-text:#fff;--warn:#e0b35c;--focus:#ffd166}}
body[data-theme=light]{color-scheme:light;--bg:#ecefeb;--panel:#fff;--panel2:#f5f7f4;--text:#17201c;--muted:#59645e;--line:#c6cec9;--accent:#1b665e;--accent-fill:#185e57;--accent-text:#fff;--good:#236c46;--good-text:#fff;--danger:#a52b24;--danger-text:#fff;--warn:#875900;--focus:#d47c00}
body[data-theme=dark]{color-scheme:dark;--bg:#111613;--panel:#1a211d;--panel2:#222b25;--text:#f2f5f1;--muted:#b8c2bc;--line:#465249;--accent:#83d8cb;--accent-fill:#17635b;--accent-text:#fff;--good:#24744d;--good-text:#fff;--danger:#a83d35;--danger-text:#fff;--warn:#e0b35c;--focus:#ffd166}
body[data-theme=contrast],body.contrast{color-scheme:dark;--bg:#000;--panel:#000;--panel2:#101010;--text:#fff;--muted:#fff;--line:#fff;--accent:#75ddff;--accent-fill:#fff;--accent-text:#000;--good:#62f49a;--good-text:#000;--danger:#ff7070;--danger-text:#000;--warn:#ffdf5d;--focus:#ffdf5d}
*{box-sizing:border-box}
[hidden]{display:none!important}
html{background:var(--bg)}
body{margin:0;min-height:100vh;background:var(--bg);color:var(--text);font:16px/1.5 system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}
button,input,select,textarea{font:inherit}
button,input,select,textarea{border:1px solid var(--line);border-radius:6px;background:var(--panel);color:var(--text)}
button{min-height:44px;padding:.58rem .88rem;cursor:pointer;display:inline-flex;align-items:center;gap:.5rem;justify-content:center;font-weight:700;transition:border-color .12s ease,background-color .12s ease}
button:hover:not(:disabled){border-color:var(--accent);background:var(--panel2)}
button.primary{background:var(--accent-fill);border-color:var(--accent-fill);color:var(--accent-text)}
button.good{background:var(--good);border-color:var(--good);color:var(--good-text)}
button.danger{background:var(--danger);border-color:var(--danger);color:var(--danger-text)}
button.primary:hover:not(:disabled),button.good:hover:not(:disabled),button.danger:hover:not(:disabled){filter:brightness(.92)}
button.ghost{background:transparent}
button:focus-visible,input:focus-visible,select:focus-visible,textarea:focus-visible,a:focus-visible{outline:4px solid var(--focus);outline-offset:2px}
button:disabled{opacity:.55;cursor:not-allowed}
body.large{font-size:19px}
body.large button,body.large input,body.large select,body.large textarea{min-height:54px}
.skip{position:absolute;left:1rem;top:-5rem;background:var(--panel);border:2px solid var(--accent);padding:.7rem;z-index:20}
.skip:focus{top:1rem}
.ico{font-size:.76rem;font-weight:850;min-width:1.5rem;text-align:center;line-height:1.35}
header{background:var(--panel);border-bottom:1px solid var(--line)}
.top{display:flex;gap:1rem;align-items:center;justify-content:space-between;max-width:1180px;margin:0 auto;padding:.8rem 1rem}
.brand{font-weight:850;font-size:1.38rem;letter-spacing:-.02em;display:flex;align-items:center;gap:.55rem}
.brand:before{content:"";width:.82rem;height:.82rem;border:3px solid var(--accent);border-radius:50%}
.net{color:var(--muted);font-size:.95rem}
.header-tools{display:flex;flex-wrap:wrap;gap:.55rem;justify-content:flex-end;align-items:center}
.toolbar-field{display:flex;align-items:center;gap:.4rem;color:var(--muted);font-size:.9rem;font-weight:700}
.toolbar-field select{width:auto;min-height:38px}
.wrap{max-width:1180px;margin:0 auto;padding:1rem 1rem 2rem}
.safety-bar{position:sticky;top:0;z-index:8;background:var(--panel);border-bottom:1px solid var(--line)}
.safety-inner{max-width:1180px;margin:0 auto;padding:.55rem 1rem;display:flex;gap:.75rem;align-items:center;justify-content:space-between}
.safety-state{min-width:0}.safety-state strong{display:block}.safety-state span{display:block;color:var(--muted);font-size:.9rem;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.status-grid{display:grid;grid-template-columns:repeat(5,minmax(0,1fr));gap:.85rem}
.metric{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:.85rem;border-top:3px solid var(--line)}
.metric.ok{border-top-color:var(--good)}
.metric.warn{border-top-color:var(--warn)}
.metric.bad{border-top-color:var(--danger)}
.metric span{display:block;color:var(--muted);font-size:.82rem;font-weight:800;text-transform:uppercase}
.metric strong{display:block;font-size:1.55rem;margin-top:.15rem;line-height:1.1}
.controls,.tabs,.mode-tabs,.speed-tabs,.cal-steps{display:flex;flex-wrap:wrap;gap:.55rem;margin:1rem 0}
.controls{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:.72rem}
.tabs{align-items:center;border-bottom:1px solid var(--line);padding:0 0 .7rem;margin-top:.85rem}
.tabs button,.mode-tabs button,.speed-tabs button,.cal-steps button{background:var(--panel);font-weight:750}
.tabs button[aria-pressed=true],.mode-tabs button[aria-pressed=true],.speed-tabs button[aria-selected=true],.cal-steps button[aria-current=step]{border-color:var(--accent);background:var(--panel2);color:var(--accent)}
.nav-more{position:relative}.nav-more summary{list-style:none;min-height:44px;padding:.58rem .88rem;border:1px solid var(--line);border-radius:6px;background:var(--panel);font-weight:750;cursor:pointer}.nav-more summary::-webkit-details-marker{display:none}.nav-more summary:after{content:" +"}.nav-more[open] summary:after{content:" −"}.nav-menu{position:absolute;right:0;top:calc(100% + .35rem);z-index:9;width:15rem;padding:.45rem;display:grid;gap:.35rem;background:var(--panel);border:1px solid var(--line);border-radius:6px}.nav-menu button{justify-content:flex-start;width:100%}
main section{display:none}
main section.active{display:block}
.panel{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:1rem;margin:1rem 0}
#dashboardBody.panel{background:transparent;border:0;box-shadow:none;padding:0;margin:1rem 0}
#dashboardBody>h2{margin:.35rem 0 1rem;font-size:1.5rem}
.panel.section-head{border-left:4px solid var(--accent)}
.panel legend{font-size:1.25rem;font-weight:850;padding:0 .25rem}
h2,h3{line-height:1.15}
.settings-grid,.tool-grid,.bench-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(280px,1fr));gap:1rem}
.settings-grid fieldset{align-self:start}
.settings-shell{display:grid;grid-template-columns:13rem minmax(0,1fr);gap:1rem;align-items:start}.settings-nav{position:sticky;top:4.5rem;display:grid;gap:.35rem}.settings-nav a{color:var(--text);text-decoration:none;padding:.5rem .6rem;border-left:3px solid transparent}.settings-nav a:hover,.settings-nav a:focus-visible{background:var(--panel2);border-left-color:var(--accent)}.settings-content .settings-grid{grid-template-columns:1fr}.settings-actions{position:sticky;bottom:0;z-index:5;background:var(--panel);border-top:2px solid var(--line);padding:.75rem;margin-top:1rem}
.field{display:grid;gap:.38rem;margin:.7rem 0}
.field label{font-weight:750}
.field small{color:var(--muted)}
.field.safety{border-left:3px solid var(--warn);padding-left:.7rem}
.field-head{display:flex;align-items:center;justify-content:space-between;gap:.5rem}
.help-button{min-height:34px;padding:.25rem .6rem;font-weight:750}
.help-panel{background:var(--panel2);border:1px solid var(--line);border-radius:6px;padding:.65rem}
.help-panel p{margin:.2rem 0}
.setting-meta{color:var(--muted);font-size:.9rem}
.field-error{color:var(--danger);font-weight:700;min-height:1.2em}
input[aria-invalid=true],select[aria-invalid=true],textarea[aria-invalid=true]{border-color:var(--danger)}
input[type=number],input[type=text],input[type=password],select,textarea{width:100%;min-height:42px;padding:.5rem .58rem;background:var(--panel)}
.controls input,.controls select{width:auto;min-width:7rem}
input[type=checkbox]{width:1.2rem;height:1.2rem;accent-color:var(--accent)}
.check-row{display:flex;align-items:center;gap:.6rem}
.button-row{display:flex;flex-wrap:wrap;gap:.55rem}
.sr{position:absolute;left:-10000px;width:1px;height:1px;overflow:hidden}
.notice{border:1px solid var(--line);border-left:4px solid var(--accent);padding:.75rem .95rem;background:var(--panel);border-radius:6px}
.warning{border-left-color:var(--warn)}
.error{border-left-color:var(--danger)}
.report{background:var(--panel2);border:1px solid var(--line);border-radius:6px;padding:.75rem;margin-top:.75rem}
.report h3{margin:.1rem 0 .5rem}
.report-item{border-left:4px solid var(--line);padding:.35rem .55rem;margin:.35rem 0}
.report-error{border-left-color:var(--danger)}
.report-warn{border-left-color:var(--warn)}
.report-info{border-left-color:var(--accent)}
.report-ok{border-left-color:var(--good)}
.status-chip{display:inline-flex;align-items:center;gap:.4rem;border:1px solid var(--line);border-radius:4px;padding:.2rem .5rem;font-weight:800}
.status-chip.ok{border-color:var(--good)}.status-chip.ok:before{content:"●";color:var(--good)}
.status-chip.warn{border-color:var(--warn)}.status-chip.warn:before{content:"▲";color:var(--warn);font-size:.7em}
.status-chip.bad{border-color:var(--danger)}.status-chip.bad:before{content:"!";color:var(--danger)}
.drive-hero{display:grid;grid-template-columns:minmax(15rem,.8fr) minmax(0,1.4fr);gap:1rem;background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:1.25rem}.drive-primary{display:flex;align-items:center;gap:1.2rem}.platter{width:7.5rem;height:7.5rem;flex:0 0 auto;border:1rem solid var(--panel2);outline:2px solid var(--line);border-radius:50%;display:grid;place-items:center}.platter:after{content:"";width:1.2rem;height:1.2rem;border-radius:50%;background:var(--accent)}.drive-speed{font-size:2rem;letter-spacing:-.03em;margin:.15rem 0}.drive-readouts{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:.75rem}.readout{border-left:3px solid var(--line);padding:.3rem .75rem}.readout span{display:block;color:var(--muted);font-size:.8rem;text-transform:uppercase;font-weight:750}.readout strong{display:block;font-size:1.25rem}.dashboard-active>.wrap>.status-grid{display:none}
.dash-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(190px,1fr));gap:.85rem}
.dash-tile,.bench-card{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:1rem;position:relative;overflow:hidden}
.dash-tile span,.bench-card span{color:var(--muted);display:block}
.dash-tile span:first-child,.bench-card span:first-child{font-weight:800;text-transform:uppercase;font-size:.82rem}
.dash-tile strong{font-size:1.62rem;display:block;line-height:1.1}
.bench-card textarea{min-height:12rem}
.progress{height:.72rem;background:var(--panel2);border:1px solid var(--line);overflow:hidden}
.progress i{display:block;height:100%;background:var(--accent-fill);width:0}
.scope{width:180px;height:180px;border:1px solid var(--line);border-radius:6px;background:var(--panel2)}
.chart{width:100%;height:240px;border:1px solid var(--line);border-radius:6px;background:var(--panel)}
.telemetry-grid{display:grid;grid-template-columns:minmax(0,2fr) minmax(220px,1fr);gap:1rem;align-items:start}
.legend{display:flex;flex-wrap:wrap;gap:.55rem;margin:.5rem 0}
.legend label{border:1px solid var(--line);border-radius:4px;padding:.3rem .68rem;background:var(--panel)}
.simple-controls button{min-width:8rem;min-height:64px}
.cal-card{display:none}
.cal-card.active-cal{display:block;grid-column:1/-1}
.preset-grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(290px,1fr));gap:1rem}
.preset-card{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:1rem}
.diff{white-space:pre-wrap;background:var(--panel2);border:1px solid var(--line);border-radius:6px;padding:.75rem;margin-top:.75rem;max-height:14rem;overflow:auto}
.log{white-space:pre-wrap;background:var(--panel2);border:1px solid var(--line);border-radius:6px;padding:1rem;min-height:8rem}
.hide{display:none!important}
@media (prefers-reduced-motion:reduce){*{scroll-behavior:auto!important;transition:none!important;animation:none!important}}
@media (max-width:800px){.status-grid{grid-template-columns:repeat(2,minmax(0,1fr))}.status-grid .metric:first-child{grid-column:1/-1}.telemetry-grid,.drive-hero,.settings-shell{grid-template-columns:1fr}.drive-primary{align-items:flex-start}.top{align-items:flex-start;flex-direction:column;gap:.55rem}.header-tools{display:grid;grid-template-columns:1fr 1fr;width:100%}.toolbar-field{width:auto;display:grid;grid-template-columns:auto minmax(0,1fr)}.toolbar-field select{width:100%}.header-tools>button{grid-column:1/-1}.tabs{align-items:stretch}.nav-more{width:100%}.nav-more summary{width:100%}.nav-menu{position:static;width:100%;margin-top:.35rem}.wrap{padding:.75rem}.metric strong{font-size:1.25rem}.controls,.button-row{display:grid;grid-template-columns:1fr 1fr}.controls input,.controls select{width:100%}.simple-controls .button-row{grid-template-columns:1fr}.settings-nav{position:static;display:flex;overflow-x:auto}.settings-nav a{min-width:max-content;border-left:0;border-bottom:3px solid transparent}.settings-nav a:hover,.settings-nav a:focus-visible{border-left:0;border-bottom-color:var(--accent)}.dash-grid,.bench-grid{grid-template-columns:1fr}.chart{height:220px}}
@media (max-width:430px){button{padding:.55rem .62rem}.controls,.button-row{grid-template-columns:1fr}.status-grid{grid-template-columns:1fr}.brand{font-size:1.32rem}.dash-tile strong,.metric strong{font-size:1.42rem}.platter{width:5rem;height:5rem;border-width:.65rem}.safety-inner button{min-width:9rem}}
</style>
</head>
<body>
<a class="skip" href="#mainContent">Skip to main controls</a>
<header><div class="top"><div><div class="brand">TT Control</div><div id="live" class="net" role="status">Loading</div></div><div><div class="net" id="networkLine"></div><div class="header-tools" aria-label="Web UI preferences"><label class="toolbar-field" for="homeSelect"><span>Home</span><select id="homeSelect"></select></label><label class="toolbar-field" for="themeSelect"><span>Theme</span><select id="themeSelect"><option value="system">System</option><option value="light">Light</option><option value="dark">Dark</option><option value="contrast">High contrast</option></select></label><button id="largeToggle" type="button">Large controls</button></div></div></div></header>
<div class="safety-bar" role="region" aria-label="Emergency control">
<div class="safety-inner"><div class="safety-state"><strong id="safetyState">Controller status</strong><span id="safetyDetail">Waiting for motor data</span></div><button class="danger" data-action="emergencyStop"><span class="ico" aria-hidden="true">!</span>Emergency stop</button></div>
</div>
<div class="wrap">
<div class="status-grid" role="region" aria-label="Current status">
<div class="metric"><span>State</span><strong id="state">-</strong></div>
<div class="metric"><span>Speed</span><strong id="speed">-</strong></div>
<div class="metric"><span>Frequency</span><strong id="frequency">-</strong></div>
<div class="metric"><span>Pitch</span><strong id="pitch">-</strong></div>
<div class="metric"><span>Amplifier</span><strong id="ampState">-</strong></div>
</div>
<div id="authPanel" class="notice warning hide" role="region" aria-label="Web access lock" aria-live="polite">
<strong id="authTitle">Read-only mode</strong>
<div class="button-row"><label for="pinInput">Web PIN</label><input id="pinInput" type="password" inputmode="numeric" autocomplete="current-password"><button id="unlockWeb" class="primary">Unlock controls</button><button id="lockWeb">Lock now</button></div>
</div>
<nav class="tabs" aria-label="Main pages">
<button id="tabDashboard" aria-controls="dashboard" aria-pressed="true" data-tab="dashboard">Dashboard</button>
<button id="tabControl" aria-controls="control" aria-pressed="false" data-tab="control">Control</button>
<button id="tabSettings" aria-controls="settings" aria-pressed="false" data-tab="settings">Tune</button>
<button id="tabPowerStage" aria-controls="powerstage" aria-pressed="false" data-tab="powerstage">Output status</button>
<button id="tabPresets" aria-controls="presets" aria-pressed="false" data-tab="presets">Presets</button>
<details class="nav-more" id="toolsNav"><summary>Tools &amp; system</summary><div class="nav-menu">
<button id="tabCalibrate" aria-controls="calibrate" aria-pressed="false" data-tab="calibrate">Calibration</button>
<button id="tabNetwork" aria-controls="network" aria-pressed="false" data-tab="network">Network</button>
<button id="tabBench" aria-controls="bench" aria-pressed="false" data-tab="bench">Bench test</button>
<button id="tabDiagnostics" aria-controls="diagnostics" aria-pressed="false" data-tab="diagnostics">Diagnostics</button>
<button id="tabErrors" aria-controls="errors" aria-pressed="false" data-tab="errors">Error log</button>
</div></details>
</nav>
<main id="mainContent" tabindex="-1">
<section id="dashboard" class="active" role="region" aria-labelledby="tabDashboard">
<div class="mode-tabs" aria-label="Dashboard modes">
<button data-mode="standard" aria-pressed="true">Standard</button>
<button data-mode="stats" aria-pressed="false">Stats</button>
<button data-mode="dim" aria-pressed="false">Dim</button>
<button data-mode="scope" aria-pressed="false">Scope</button>
<button data-mode="cpu" aria-pressed="false">CPU</button>
<button data-mode="memory" aria-pressed="false">Memory</button>
<button data-mode="flash" aria-pressed="false">Flash</button>
</div>
<div id="dashboardBody" class="panel"></div>
</section>
<section id="control" role="region" aria-labelledby="tabControl" hidden>
<div class="panel simple-controls">
<h2>Simple control</h2>
<div class="button-row"><button class="good" data-action="start"><span class="ico" aria-hidden="true">RUN</span>Start</button><button class="danger" data-action="emergencyStop"><span class="ico" aria-hidden="true">!</span>Emergency stop</button><button class="danger" data-action="stop"><span class="ico" aria-hidden="true">STP</span>Stop</button><button data-action="toggleStandby"><span class="ico" aria-hidden="true">PWR</span>Standby / wake</button></div>
<div class="button-row"><button data-speed="0"><span class="ico" aria-hidden="true">33</span>33 RPM</button><button data-speed="1"><span class="ico" aria-hidden="true">45</span>45 RPM</button><button data-speed="2"><span class="ico" aria-hidden="true">78</span>78 RPM</button><button data-action="resetPitch"><span class="ico" aria-hidden="true">PIT</span>Reset pitch</button></div>
<div class="field"><label for="simplePitch">Pitch percent</label><input id="simplePitch" type="number" min="-50" max="50" step="0.1" value="0"></div><button id="setSimplePitch">Set pitch</button>
</div>
</section>
<section id="settings" role="region" aria-labelledby="tabSettings" hidden>
<div class="panel section-head">
<h2>Motor tuning</h2>
<div id="settingsDirty" class="notice warning hide" aria-live="polite"></div>
<div class="field"><label for="settingsSearch">Search settings</label><input id="settingsSearch" type="text" placeholder="Search by label or help text"></div>
<div id="settingsReview" class="diff hide" aria-live="polite"></div>
</div>
<div class="settings-shell"><nav id="settingsNav" class="settings-nav" aria-label="Settings sections"></nav><div class="settings-content">
<div id="globalSettings" class="settings-grid"></div>
<div class="panel" id="speed-settings-section">
<h2>Speed settings</h2>
<div class="speed-tabs" role="tablist" aria-label="Speed settings"><button id="speedTab33" role="tab" aria-controls="speedSettings" data-speed-tab="0" aria-selected="true" tabindex="0">33 RPM</button><button id="speedTab45" role="tab" aria-controls="speedSettings" data-speed-tab="1" aria-selected="false" tabindex="-1">45 RPM</button><button id="speedTab78" role="tab" aria-controls="speedSettings" data-speed-tab="2" aria-selected="false" tabindex="-1">78 RPM</button></div>
<div id="speedSettings" class="settings-grid"></div>
</div>
</div></div>
<div class="settings-actions"><div class="button-row"><button class="primary" id="applySave">Save settings</button><button id="applyOnly">Apply without saving</button><button id="reviewSettings">Review changes</button><button id="discardSettings">Discard changes</button><button id="resetRuntime">Reset runtime</button><button class="danger" id="factoryReset">Factory reset</button></div></div>
</section>
<section id="powerstage" role="region" aria-labelledby="tabPowerStage" hidden>
<div id="powerStageBody"></div>
</section>
<section id="calibrate" role="region" aria-labelledby="tabCalibrate" hidden>
<div class="panel section-head">
<h2>Calibration workflow</h2>
<div id="calStepper" class="cal-steps" aria-label="Calibration steps"></div>
</div>
<div class="tool-grid" id="calibrationTools"></div>
</section>
<section id="network" role="region" aria-labelledby="tabNetwork" hidden>
<div class="panel"><div id="networkStatus"></div><div id="networkDirty" class="notice warning hide" aria-live="polite"></div><div class="button-row"><button class="primary" id="saveNetwork">Save and reconnect</button><button id="discardNetwork">Discard changes</button><button id="scanNetworks">Scan networks</button></div></div>
<div id="networkForm" class="settings-grid"></div>
<div class="panel"><h2>Saved credentials</h2><p class="net">Blank password fields keep the existing password. Use these controls only when you intend to remove a saved credential.</p><label class="check-row"><input id="clearStationPassword" type="checkbox"> Remove saved Wi-Fi password</label><label class="check-row"><input id="clearApPassword" type="checkbox"> Remove setup AP password and make it open</label></div>
<div id="scanResults" class="panel"></div>
</section>
<section id="presets" role="region" aria-labelledby="tabPresets" hidden>
<div class="panel"><h2>Compare preset slots</h2><div class="button-row"><select id="compareA" aria-label="First preset slot"></select><select id="compareB" aria-label="Second preset slot"></select><button id="comparePresets">Compare</button></div><div id="presetCompare" class="diff hide" aria-live="polite"></div></div>
<div class="preset-grid" id="presetGrid"></div>
</section>
<section id="bench" role="region" aria-labelledby="tabBench" hidden>
<div id="benchBody"></div>
</section>
<section id="diagnostics" role="region" aria-labelledby="tabDiagnostics" hidden>
<div id="diagnosticsBody" class="panel"></div>
<div class="panel"><h2>Recent events</h2><div id="eventFeed" class="log"></div></div>
<div class="panel"><h2>Backup</h2><div class="button-row"><button id="exportBackup">Export full backup</button><button id="validateBackup">Validate import</button><button id="importBackup" class="primary">Import backup</button></div><textarea id="backupText" rows="10" aria-label="Backup JSON"></textarea><div id="backupReport" class="report hide" aria-live="polite"></div></div>
</section>
<section id="errors" role="region" aria-labelledby="tabErrors" hidden>
<div class="panel"><button id="clearErrors">Clear error log</button></div>
<div id="errorLog" class="log"></div>
</section>
</main>
</div>
<script>
let speedNames=["33 RPM","45 RPM","78 RPM"],options={},globalGroups=[],speedFields=[],networkFields=[];
let statusData=null,settingsData=null,networkData=null,presetsData=null,diagnosticsData=null,baselineSettings=null,baselineNetwork=null,authState=null,currentTab="dashboard",dashboardMode="standard",speedTab=0;
let authToken="";
let deviceHomePage=0;
let lastState="",lastSpeed=-1,lastAmpState="";
let activeCalStep=0;
const telemetrySeries={frequency:true,pitch:true,amp:true,rpm:true};
const telemetry=[],events=[],MAX_TELEMETRY=180,MAX_EVENTS=60;
const homeTabs=["dashboard","control","settings","calibrate","network","presets","bench","diagnostics","errors"];
const tabNames={dashboard:"Dashboard",control:"Control",settings:"Settings",powerstage:"Output status",calibrate:"Calibrate",network:"Network",presets:"Presets",bench:"Bench",diagnostics:"Diagnostics",errors:"Errors"};
const speedFieldGroups=[
["Frequency",["frequency","minFrequency","maxFrequency","filterType","iirAlpha","firProfile"]],
["Phase",["phase0","phase1","phase2","phase3"]],
["Startup",["softStartDuration","startupKick","startupKickDuration","startupKickRampDuration"]],
["Amplitude",["reducedAmplitude","amplitudeDelay","gain0","gain1","gain2","gain3"]],
["Closed-loop tuning",["closedLoopDeadbandRpm","closedLoopLockToleranceRpm","closedLoopLockTimeMs","closedLoopKp","closedLoopKi","closedLoopKd","closedLoopIntegralLimitHz","closedLoopCorrectionLimitHz","closedLoopSlewLimitHzPerSec","closedLoopRampKp","closedLoopRampCorrectionLimitHz"]]
];
const networkFieldGroups=[
["Connection",["enabled","mode","hostname","standbyMode"]],
["Station",["ssid","hiddenSsid","password"]],
["IP and fallback",["dhcp","staticIp","gateway","subnet","dns","apFallback"]],
["Setup AP",["apSsid","apPassword","apChannel"]],
["Web access",["readOnlyMode","deviceLockEnabled","webPin","webHomePage"]]
];
const presetGlobalMap={pm:"phaseMode",maxAmp:"maxAmplitude",ssCurve:"softStartCurve",vfBlend:"vfBlend",vfLF:"vfLowFreq",vfLL:"vfLowLevel",vfMF:"vfMidFreq",vfML:"vfMidLevel",vfBase:"vfBaseFreq",clEn:"closedLoopEnabled",clCtrl:"closedLoopControlMode",clMd:"closedLoopSensorMode",clCpr:"closedLoopCountsPerRev",clEdge:"closedLoopPulseEdge",clQuad:"closedLoopQuadratureMode",clRev:"closedLoopReverseDirection",clDir:"closedLoopDirectionFaultAction",clDb:"closedLoopDebounceUs",clTo:"closedLoopTimeoutMs",clEng:"closedLoopEngageDelayMs",clUpd:"closedLoopUpdateIntervalMs",clAlpha:"closedLoopFilterAlpha",clDbnd:"closedLoopDeadbandRpm",clLock:"closedLoopLockToleranceRpm",clLockMs:"closedLoopLockTimeMs",clKp:"closedLoopKp",clKi:"closedLoopKi",clKd:"closedLoopKd",clILim:"closedLoopIntegralLimitHz",clCLim:"closedLoopCorrectionLimitHz",clSlew:"closedLoopSlewLimitHzPerSec",clDrop:"closedLoopDropoutAction",clReqSig:"closedLoopRequireSignalBeforeEngage",clReqNear:"closedLoopRequireNearTargetBeforeEngage",clEngTol:"closedLoopEngageToleranceRpm",clRamp:"closedLoopRampMode",clRampKp:"closedLoopRampKp",clRampLim:"closedLoopRampCorrectionLimitHz",clPitchMode:"closedLoopPitchTargetMode",clPitchSlew:"closedLoopPitchSlewRpmPerSec",clPitchReset:"closedLoopPitchResetThresholdRpm",clSatMs:"closedLoopSaturationTimeMs",clSatAct:"closedLoopSaturationAction",clMinRpm:"closedLoopPlausibilityMinRpm",clMaxRpm:"closedLoopPlausibilityMaxRpm",clPlausAct:"closedLoopPlausibilityAction",clLockTo:"closedLoopLockTimeoutMs",clLockAct:"closedLoopLockTimeoutAction",clAmpRec:"closedLoopAmpRecoveryMode",clAmpRecMs:"closedLoopAmpRecoveryDelayMs",brkMd:"brakeMode",brkDur:"brakeDuration",brkPG:"brakePulseGap",brkSF:"brakeStartFreq",brkStF:"brakeStopFreq",brkCut:"softStopCutoff"};
presetGlobalMap.smooth="smoothSwitching";presetGlobalMap.swDur="switchRampDuration";presetGlobalMap.ramp="rampType";presetGlobalMap.top="motorTopology";presetGlobalMap.phSlew="phaseSlewDegreesPerSecond";presetGlobalMap.gainSlew="gainSlewPercentPerSecond";
const presetSpeedMap={f:"frequency",minF:"minFrequency",maxF:"maxFrequency",ssD:"softStartDuration",rAmp:"reducedAmplitude",aDly:"amplitudeDelay",kick:"startupKick",kDur:"startupKickDuration",kRmp:"startupKickRampDuration",fTyp:"filterType",iir:"iirAlpha",fir:"firProfile"};
const $=id=>document.getElementById(id);
function esc(v){return String(v??"").replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]))}
function clone(v){return JSON.parse(JSON.stringify(v))}
async function api(path,opts={}){opts.headers=Object.assign({},opts.headers||{});if(authToken)opts.headers["X-TTControl-Token"]=authToken;const r=await fetch(path,opts);const t=await r.text();let data={};try{data=t?JSON.parse(t):{}}catch(e){throw new Error(t||r.statusText)}if(!r.ok){if(r.status===401)loadAuth();throw new Error(data.error||r.statusText)}return data}
function setLive(msg){$("live").textContent=msg}
function statusClass(state){state=String(state||"").toUpperCase();if(state.includes("RUN"))return"ok";if(state.includes("START")||state.includes("RAMP")||state.includes("BRAK"))return"warn";if(state.includes("STOP")||state.includes("STANDBY"))return"warn";return""}
function addEvent(msg){events.unshift(`${new Date().toLocaleTimeString()} ${msg}`);while(events.length>MAX_EVENTS)events.pop();renderEventFeed()}
function renderEventFeed(){const box=$("eventFeed");if(box)box.textContent=events.join("\n")||"No recent events"}
function is78Enabled(){return !(settingsData&&settingsData.global&&settingsData.global.enable78rpm===false)}
function disabled78Message(){return"78 RPM is disabled. Enable 78 RPM in Settings before selecting it."}
function isEcoStandbyMode(){return Number(networkData?.config?.standbyMode ?? statusData?.network?.standbyMode ?? 0)===1}
function isStandbyActive(){return !!(statusData&&statusData.motor&&statusData.motor.standby)}
function setStandbyButtonState(locked=false){const ecoLocked=isEcoStandbyMode()&&isStandbyActive();document.querySelectorAll('[data-action="toggleStandby"]').forEach(el=>{el.disabled=!!locked||ecoLocked;el.title=ecoLocked?"Eco standby has turned Wi-Fi off. Wake from the device to reconnect.":""});return ecoLocked}
function sync78Controls(locked=false){const disabled=!is78Enabled();document.querySelectorAll('button[data-speed="2"],button[data-bench-speed="2"],button[data-speed-tab="2"]').forEach(el=>{el.hidden=disabled;el.disabled=!!locked||disabled;el.title=disabled?disabled78Message():""});document.querySelectorAll("select").forEach(el=>{if(!el.id||!el.id.startsWith("cal"))return;[...el.options].forEach(o=>{if(Number(o.value)===2)o.hidden=disabled});if(disabled&&Number(el.value)===2)el.value="0"})}
function setLockedUI(){const locked=authState&&authState.required&&!authState.unlocked;document.querySelectorAll("[data-action],button[data-speed],[data-bench],[data-bench-speed],#homeSelect,#setPitch,#setSimplePitch,#benchSetPitch,#relayTest,#applySave,#applyOnly,#factoryReset,#resetRuntime,#saveNetwork,#clearErrors,#importBackup").forEach(el=>{if(el)el.disabled=!!locked});document.querySelectorAll("[data-pa]").forEach(el=>{if(el)el.disabled=!!(locked&&!["preview","previewImport","export"].includes(el.dataset.pa))});setStandbyButtonState(!!locked);sync78Controls(!!locked)}
function renderAuth(){const p=$("authPanel");if(!p||!authState){return}if(!authState.required){p.classList.add("hide");setLockedUI();return}p.classList.remove("hide");const unlocked=!!authState.unlocked;$("authTitle").textContent=unlocked?"Controls unlocked":"PIN required: enter PIN to change controls or settings";$("unlockWeb").hidden=unlocked;$("pinInput").hidden=unlocked;document.querySelector('label[for="pinInput"]').hidden=unlocked;$("lockWeb").hidden=!unlocked;setLockedUI()}
async function loadAuth(){authState=await api("/api/auth");renderAuth()}
async function unlockWeb(){const res=await api("/api/auth",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({pin:$("pinInput").value})});authToken=res.token||"";try{sessionStorage.setItem("ttc_token",authToken)}catch(e){}authState=res;$("pinInput").value="";renderAuth();addEvent("Web controls unlocked")}
async function lockWeb(){await api("/api/auth",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({action:"logout"})});authToken="";try{sessionStorage.removeItem("ttc_token")}catch(e){}await loadAuth();addEvent("Controls locked")}
function inputId(scope,key,index){return `${scope}_${index??"g"}_${key}`}
function globalFields(){return globalGroups.flatMap(g=>g[1]||[])}
function allSettingFields(){return [...globalFields(),...speedFields]}
function findField(fields,key){return fields.find(f=>f.k===key)}
function fieldGroups(fields,groups){const used=new Set(),out=[];for(const [title,keys] of groups){const list=[];for(const key of keys){const f=findField(fields,key);if(f){list.push(f);used.add(f.k)}}if(list.length)out.push([title,list])}const remaining=fields.filter(f=>!used.has(f.k));if(remaining.length)out.push(["Other",remaining]);return out}
function appendFieldGroup(root,legend,fields,scope,source,index){const p=document.createElement("fieldset");p.className="panel";p.innerHTML=`<legend>${esc(legend)}</legend>`;for(const f of fields){let value;if(scope==="speed")value=f.k.startsWith("phase")?source.phaseOffset[Number(f.k.slice(5))]:f.k.startsWith("gain")?source.channelAmplitude[Number(f.k.slice(4))]:source[f.k];else{value=source[f.k];if(f.t==="password")value=""}p.appendChild(makeField(scope,f,value,index))}root.appendChild(p)}
function optionLabel(key,value){const found=(options[key]||[]).find(o=>Number(o[0])===Number(value));return found?found[1]:String(value)}
function pathLabel(path){const parts=path.split(".");if(parts[0]==="global"){const f=findField(globalFields(),parts[1]);return f?f.l:path}if(parts[0]==="network"){if(parts[1]==="passwordSet")return "Wi-Fi password state";if(parts[1]==="apPasswordSet")return "Setup AP password state";const f=findField(networkFields,parts[1]);return f?f.l:path}if(parts[0]==="speeds"){const index=Number(parts[1]);if(parts[2]==="phaseOffset")return `${speedNames[index]} phase ${Number(parts[3])+1} offset`;const f=findField(speedFields,parts[2]);return f?`${speedNames[index]} ${f.l}`:path}return path}
function isSafetyPath(path){const parts=path.split(".");if(parts[0]==="global"){const f=findField(globalFields(),parts[1]);return !!(f&&f.safety)}if(parts[0]==="speeds"){const key=parts[2]==="phaseOffset"?`phase${parts[3]}`:parts[2];const f=findField(speedFields,key);return !!(f&&f.safety)}return false}
function flatten(obj,prefix="",out={}){if(Array.isArray(obj)){obj.forEach((v,i)=>flatten(v,prefix?`${prefix}.${i}`:String(i),out));return out}if(obj&&typeof obj==="object"){Object.keys(obj).forEach(k=>flatten(obj[k],prefix?`${prefix}.${k}`:k,out));return out}out[prefix]=obj;return out}
function sameValue(a,b){if(typeof a==="number"||typeof b==="number")return Math.abs(Number(a)-Number(b))<0.0001;return String(a)===String(b)}
function diffs(from,to){const a=flatten(from),b=flatten(to),keys=new Set([...Object.keys(a),...Object.keys(b)]),out=[];keys.forEach(k=>{if(!sameValue(a[k],b[k]))out.push({path:k,from:a[k],to:b[k]})});return out}
function displayValue(path,value){if(typeof value==="boolean")return value?"on":"off";const parts=path.split(".");let f=null;if(parts[0]==="global")f=findField(globalFields(),parts[1]);if(parts[0]==="network")f=findField(networkFields,parts[1]);if(parts[0]==="speeds"){const key=parts[2]==="phaseOffset"?`phase${parts[3]}`:parts[2];f=findField(speedFields,key)}if(f&&f.t==="select")return optionLabel(f.o,value);return String(value)}
function validIpAddr(v){return /^(\d{1,3}\.){3}\d{1,3}$/.test(v)&&v.split(".").every(x=>Number(x)>=0&&Number(x)<=255)}
function applyTimingForKey(key){const nextStart=new Set(["maxAmplitude","rampType","softStartCurve","autoStart","softStartDuration","reducedAmplitude","amplitudeDelay","startupKick","startupKickDuration","startupKickRampDuration"]),nextStop=new Set(["brakeMode","brakeDuration","brakePulseGap","brakeStartFreq","brakeStopFreq","softStopCutoff"]),stopped=new Set(["relayActiveHigh","muteRelayLinkStandby","muteRelayLinkStartStop","powerOnRelayDelay"]);if(nextStart.has(key))return"Applies on the next motor start";if(nextStop.has(key))return"Applies on the next stop";if(stopped.has(key))return"Change while stopped; applies on the next relay transition";return"Applies immediately"}
function fieldHelpMeta(field){const bits=[];if(field.unit)bits.push(`Unit: ${field.unit}`);if(field.t==="number")bits.push(`Range: ${field.min} to ${field.max}, step ${field.step}`);if(field.t==="select")bits.push(`Choices: ${(options[field.o]||[]).map(o=>o[1]).join(", ")}`);if(field.maxLength)bits.push(`Maximum length: ${field.maxLength}`);if(field.t==="password"&&field.minLength)bits.push(`Minimum length when changed: ${field.minLength}`);bits.push(applyTimingForKey(field.k));bits.push(`Key: ${field.k}`);return bits}
function fieldHelpHtml(id,field){const meta=fieldHelpMeta(field),help=field.help||"No extra guidance is available for this setting.";return `<div id="${id}_detail" class="help-panel hide"><p>${esc(help)}</p>${field.safety?`<p><strong>Safety-related:</strong> changes can affect motor drive, relay state, or output behavior.</p>`:""}<p class="setting-meta">${esc(meta.join(" | "))}</p></div>`}
function toggleFieldHelp(button){const panel=$(button.dataset.help);if(!panel)return;const open=panel.classList.toggle("hide")===false;button.setAttribute("aria-expanded",String(open))}
function makeField(scope,field,value,index){const id=inputId(scope,field.k,index);const wrap=document.createElement("div");wrap.className=`field${field.safety?" safety":""}`;wrap.dataset.search=`${field.l||""} ${field.help||""} ${field.k||""}`.toLowerCase();const helpButton=`<button type="button" class="help-button" data-help="${id}_detail" aria-controls="${id}_detail" aria-expanded="false" aria-label="Help for ${esc(field.l)}">Help</button>`;const help=fieldHelpHtml(id,field);const err=`<div id="${id}_err" class="field-error" aria-live="polite"></div>`;const described=`aria-describedby="${id}_detail ${id}_err" aria-invalid="false"`;if(field.t==="checkbox"){wrap.innerHTML=`<div class="field-head"><label class="check-row"><input id="${id}" type="checkbox" ${described}${value?" checked":""}> <span>${esc(field.l)}</span></label>${helpButton}</div>${help}${err}`;wrap.querySelector("[data-help]").onclick=e=>toggleFieldHelp(e.currentTarget);return wrap}let control="";if(field.t==="select"){control=`<select id="${id}" ${described}>${(options[field.o]||[]).map(([v,l])=>`<option value="${v}"${Number(value)===Number(v)?" selected":""}>${esc(l)}</option>`).join("")}</select>`}else{const type=field.t==="password"?"password":field.t==="text"?"text":"number";let attrs=` type="${type}" value="${esc(value??"")}" ${described}`;if(field.t==="number")attrs+=` min="${field.min}" max="${field.max}" step="${field.step}"`;if(field.maxLength)attrs+=` maxlength="${field.maxLength}"`;if(field.t==="password")attrs+=` autocomplete="new-password"`;control=`<input id="${id}"${attrs}>`}wrap.innerHTML=`<div class="field-head"><label for="${id}">${esc(field.l)}</label>${helpButton}</div>${control}${help}${err}`;wrap.querySelector("[data-help]").onclick=e=>toggleFieldHelp(e.currentTarget);return wrap}
function fieldValue(scope,field,index){const el=$(inputId(scope,field.k,index));if(!el)return null;if(field.t==="checkbox")return el.checked;if(field.t==="number"||field.t==="select")return Number(el.value);return el.value}
function setFieldError(id,message,show=true){const el=$(id),err=$(`${id}_err`);if(el)el.setAttribute("aria-invalid",message?"true":"false");if(err&&show)err.textContent=message||"";return !message}
function validateOne(scope,field,index,show=true){const id=inputId(scope,field.k,index),el=$(id);if(!el)return true;let message="";if(field.t==="number"){if(el.value==="")message="Required.";else{const n=Number(el.value);if(!Number.isFinite(n))message="Enter a number.";else if(field.min!==undefined&&n<Number(field.min))message=`Minimum is ${field.min}.`;else if(field.max!==undefined&&n>Number(field.max))message=`Maximum is ${field.max}.`}}else if(field.maxLength&&el.value.length>field.maxLength)message=`Maximum length is ${field.maxLength} characters.`;if(field.format==="ip"&&el.value&&!validIpAddr(el.value.trim()))message="Use an IPv4 address like 192.168.1.50.";if(field.t==="password"&&el.value&&field.minLength&&el.value.length<field.minLength)message=`Use at least ${field.minLength} characters, or leave blank if allowed.`;return setFieldError(id,message,show)}
function validateSettingsForm(show=true){let ok=true;globalFields().forEach(f=>{ok=validateOne("global",f,undefined,show)&&ok});speedFields.forEach(f=>{ok=validateOne("speed",f,speedTab,show)&&ok});if(!ok)return false;captureSpeedTab();const s=settingsData.speeds[speedTab];const min=s.minFrequency,max=s.maxFrequency,f=s.frequency;if(min>max){setFieldError(inputId("speed","minFrequency",speedTab),"Minimum must not exceed maximum.",show);setFieldError(inputId("speed","maxFrequency",speedTab),"Maximum must be at least minimum.",show);ok=false}if(f<min||f>max){setFieldError(inputId("speed","frequency",speedTab),"Frequency must be between minimum and maximum.",show);ok=false}const g=currentSettings(false).global;if(g.ampTempWarnC!==undefined&&g.ampTempShutdownC!==undefined&&g.ampTempWarnC>=g.ampTempShutdownC){setFieldError(inputId("global","ampTempWarnC"),"Warning must be below shutdown.",show);setFieldError(inputId("global","ampTempShutdownC"),"Shutdown must be above warning.",show);ok=false}if(g.closedLoopPlausibilityMinRpm!==undefined&&g.closedLoopPlausibilityMaxRpm!==undefined&&g.closedLoopPlausibilityMinRpm>g.closedLoopPlausibilityMaxRpm){setFieldError(inputId("global","closedLoopPlausibilityMinRpm"),"Minimum must not exceed maximum.",show);setFieldError(inputId("global","closedLoopPlausibilityMaxRpm"),"Maximum must be at least minimum.",show);ok=false}return ok}
function validateNetworkForm(show=true){let ok=true;networkFields.forEach(f=>{ok=validateOne("network",f,undefined,show)&&ok});if(!ok)return false;const cfg=gatherNetwork();if(Number(cfg.mode)!==0&&!cfg.ssid){setFieldError(inputId("network","ssid"),"SSID is required for station mode.",show);ok=false}if(!cfg.dhcp){["staticIp","gateway","subnet","dns"].forEach(k=>{if(!cfg[k]){setFieldError(inputId("network",k),"Required when DHCP is off.",show);ok=false}})}if(!cfg.apSsid){setFieldError(inputId("network","apSsid"),"Setup AP name is required.",show);ok=false}return ok}
function newReport(){return{errors:0,warnings:0,infos:0,items:[]}}
function reportIssue(r,kind,path,msg){if(kind==="error")r.errors++;else if(kind==="warn")r.warnings++;else r.infos++;r.items.push({kind,path,msg})}
function validateImportField(r,field,value,path,required=false){if(!field){reportIssue(r,"warn",path,"This field is not available in this firmware.");return}if(value===undefined||value===null||value===""){if(required)reportIssue(r,"error",path,"Required value is missing.");return}if(field.t==="checkbox"&&typeof value!=="boolean")reportIssue(r,"error",path,"Expected on/off value.");if((field.t==="number"||field.t==="select")&&typeof value!=="number")reportIssue(r,"error",path,"Expected a JSON number.");if((field.t==="text"||field.t==="password")&&typeof value!=="string")reportIssue(r,"error",path,"Expected text.");if((field.t==="number"||field.t==="select")&&typeof value==="number"){if(!Number.isFinite(value))reportIssue(r,"error",path,"Number is not finite.");else{if(field.min!==undefined&&value<Number(field.min))reportIssue(r,"error",path,`Below minimum ${field.min}.`);if(field.max!==undefined&&value>Number(field.max))reportIssue(r,"error",path,`Above maximum ${field.max}.`)}}if(field.t==="select"&&typeof value==="number"&&(options[field.o]||[]).length&&!options[field.o].some(o=>Number(o[0])===Number(value)))reportIssue(r,"error",path,"Unknown choice value.");if(field.maxLength&&typeof value==="string"&&value.length>field.maxLength)reportIssue(r,"error",path,`Longer than ${field.maxLength} characters.`);if(field.format==="ip"&&typeof value==="string"&&value&& !validIpAddr(value.trim()))reportIssue(r,"error",path,"Invalid IPv4 address.");if(field.t==="password"&&typeof value==="string"&&value&&field.minLength&&value.length<field.minLength)reportIssue(r,"error",path,`Use at least ${field.minLength} characters, or leave it blank to keep the saved value.`)}
function mergeReportInto(target,source,prefix){source.items.forEach(i=>reportIssue(target,i.kind,prefix?`${prefix}: ${i.path}`:i.path,i.msg))}
function validateSpeedRelationship(r,s,path){if(!s)return;const min=s.minFrequency??s.minF,max=s.maxFrequency??s.maxF,f=s.frequency??s.f;if(typeof min==="number"&&typeof max==="number"&&min>max)reportIssue(r,"error",path,"Minimum frequency is higher than maximum frequency.");if(typeof f==="number"&&typeof min==="number"&&typeof max==="number"&&(f<min||f>max))reportIssue(r,"error",path,"Frequency is outside this speed's minimum and maximum range.")}
function validateSettingsImportObject(obj){const r=newReport();if(!obj||typeof obj!=="object"||Array.isArray(obj)){reportIssue(r,"error","settings","Settings import must be a JSON object.");return r}const g=obj.global;if(!g||typeof g!=="object"||Array.isArray(g))reportIssue(r,"error","settings.global","Global settings object is missing.");else{Object.keys(g).forEach(k=>{if(k!=="schemaVersion"&&!findField(globalFields(),k)&&k!=="totalRuntime")reportIssue(r,"warn",`settings.global.${k}`,"This setting is not used by this firmware.");});globalFields().forEach(f=>{if(Object.prototype.hasOwnProperty.call(g,f.k))validateImportField(r,f,g[f.k],`settings.global.${f.k}`)})}const speeds=obj.speeds;if(!Array.isArray(speeds))reportIssue(r,"error","settings.speeds","Speeds must be an array.");else{if(speeds.length!==3)reportIssue(r,"warn","settings.speeds","Expected three speed entries.");speeds.slice(0,3).forEach((s,i)=>{if(!s||typeof s!=="object"||Array.isArray(s)){reportIssue(r,"error",`settings.speeds.${i}`,"Speed entry must be an object.");return}Object.keys(s).forEach(k=>{if(k!=="phaseOffset"&&!findField(speedFields,k))reportIssue(r,"warn",`settings.speeds.${i}.${k}`,"This speed setting is not used by this firmware.");});speedFields.forEach(f=>{if(f.k.startsWith("phase"))return;if(Object.prototype.hasOwnProperty.call(s,f.k))validateImportField(r,f,s[f.k],`settings.speeds.${i}.${f.k}`)});if(Object.prototype.hasOwnProperty.call(s,"phaseOffset")){if(!Array.isArray(s.phaseOffset))reportIssue(r,"error",`settings.speeds.${i}.phaseOffset`,"Phase offsets must be an array.");else s.phaseOffset.slice(0,4).forEach((v,p)=>validateImportField(r,findField(speedFields,`phase${p}`),v,`settings.speeds.${i}.phaseOffset.${p}`))}validateSpeedRelationship(r,s,`settings.speeds.${i}`)})}return r}
function validateNetworkImportObject(cfg){const r=newReport();if(!cfg||typeof cfg!=="object"||Array.isArray(cfg)){reportIssue(r,"error","network.config","Network config must be a JSON object.");return r}Object.keys(cfg).forEach(k=>{if(!["passwordSet","apPasswordSet","webPinSet"].includes(k)&&!findField(networkFields,k))reportIssue(r,"warn",`network.config.${k}`,"This network setting is not used by this firmware.");});networkFields.forEach(f=>{if(Object.prototype.hasOwnProperty.call(cfg,f.k))validateImportField(r,f,cfg[f.k],`network.config.${f.k}`)});if(Number(cfg.mode)!==0&&!cfg.ssid)reportIssue(r,"error","network.config.ssid","SSID is required for station mode.");if(cfg.dhcp===false)["staticIp","gateway","subnet","dns"].forEach(k=>{if(!cfg[k])reportIssue(r,"error",`network.config.${k}`,"Required when DHCP is off.")});if(!cfg.apSsid)reportIssue(r,"error","network.config.apSsid","Setup AP SSID is required.");return r}
function validatePresetImportObject(obj){const r=newReport();if(!obj||typeof obj!=="object"||Array.isArray(obj)){reportIssue(r,"error","preset","Preset import must be a JSON object.");return r}Object.keys(obj).forEach(k=>{if(k!=="speeds"&&k!=="clT"&&k!=="clTune"&&!presetGlobalMap[k])reportIssue(r,"warn",k,"This preset key is not used by this firmware.");});Object.keys(presetGlobalMap).forEach(k=>{if(Object.prototype.hasOwnProperty.call(obj,k)){const field=findField(globalFields(),presetGlobalMap[k]);if(field)validateImportField(r,field,obj[k],k)}});if(Object.prototype.hasOwnProperty.call(obj,"clT")){if(!Array.isArray(obj.clT))reportIssue(r,"error","clT","Closed-loop target RPM values must be an array.");else["closedLoopTargetRpm33","closedLoopTargetRpm45","closedLoopTargetRpm78"].forEach((k,i)=>{if(i<obj.clT.length)validateImportField(r,findField(globalFields(),k),obj.clT[i],`clT.${i}`)})}if(Object.prototype.hasOwnProperty.call(obj,"clTune")){if(!Array.isArray(obj.clTune))reportIssue(r,"error","clTune","Closed-loop tuning must be an array.");else if(obj.clTune.length>3)reportIssue(r,"warn","clTune","Only the first three closed-loop tuning entries are imported.")}if(Object.prototype.hasOwnProperty.call(obj,"speeds")){if(!Array.isArray(obj.speeds))reportIssue(r,"error","speeds","Speeds must be an array.");else{if(obj.speeds.length>3)reportIssue(r,"warn","speeds","Only the first three speed entries are imported.");obj.speeds.slice(0,3).forEach((s,i)=>{if(!s||typeof s!=="object"||Array.isArray(s)){reportIssue(r,"error",`speeds.${i}`,"Speed entry must be an object.");return}Object.keys(s).forEach(k=>{if(k!=="ph"&&k!=="gain"&&!presetSpeedMap[k])reportIssue(r,"warn",`speeds.${i}.${k}`,"This preset speed key is not used by this firmware.");});Object.keys(presetSpeedMap).forEach(k=>{if(Object.prototype.hasOwnProperty.call(s,k)){const field=findField(speedFields,presetSpeedMap[k]);if(field)validateImportField(r,field,s[k],`speeds.${i}.${k}`)}});if(Object.prototype.hasOwnProperty.call(s,"ph")){if(!Array.isArray(s.ph))reportIssue(r,"error",`speeds.${i}.ph`,"Phase offsets must be an array.");else s.ph.slice(0,4).forEach((v,p)=>validateImportField(r,findField(speedFields,`phase${p}`),v,`speeds.${i}.ph.${p}`))}if(Object.prototype.hasOwnProperty.call(s,"gain")){if(!Array.isArray(s.gain))reportIssue(r,"error",`speeds.${i}.gain`,"Channel gains must be an array.");else s.gain.slice(0,4).forEach((v,p)=>validateImportField(r,findField(speedFields,`gain${p}`),v,`speeds.${i}.gain.${p}`))}validateSpeedRelationship(r,s,`speeds.${i}`)})}}else reportIssue(r,"warn","speeds","No speed entries are included; missing fields will stay unchanged in the target preset.");return r}
function validateBackupObject(b){const r=newReport();if(!b||typeof b!=="object"||Array.isArray(b)){reportIssue(r,"error","backup","Backup import must be a JSON object.");return r}if(b.settings)mergeReportInto(r,validateSettingsImportObject(b.settings),"settings");else reportIssue(r,"warn","settings","No motor settings are included.");if(b.network&&b.network.config){mergeReportInto(r,validateNetworkImportObject(b.network.config),"network");reportIssue(r,"info","network","Wi-Fi passwords and the web PIN are intentionally not imported from backups.");}if(Array.isArray(b.presets)){b.presets.forEach((p,i)=>{if(!p||typeof p!=="object"){reportIssue(r,"error",`presets.${i}`,"Preset entry must be an object.");return}if(typeof p.slot!=="number"||p.slot<0||p.slot>=5)reportIssue(r,"error",`presets.${i}.slot`,"Preset slot must be 0 through 4.");if(p.json){try{mergeReportInto(r,validatePresetImportObject(JSON.parse(p.json)),`presets.${i}.json`)}catch(e){reportIssue(r,"error",`presets.${i}.json`,"Preset JSON is not valid.")}}})}else if(b.presets!==undefined)reportIssue(r,"error","presets","Presets must be an array.");if(!r.errors&&!r.warnings)reportIssue(r,"info","import","Validation passed with no issues.");return r}
function renderReport(el,title,r,extra=""){if(!el)return;el.classList.remove("hide");const summary=`${r.errors} error${r.errors===1?"":"s"}, ${r.warnings} warning${r.warnings===1?"":"s"}, ${r.infos} note${r.infos===1?"":"s"}`;el.innerHTML=`<h3>${esc(title)}</h3><p>${esc(summary)}</p>${extra}${r.items.map(i=>`<div class="report-item report-${i.kind==="warn"?"warn":i.kind}"><strong>${esc(i.kind==="warn"?"Warning":i.kind==="error"?"Error":"Note")}:</strong> ${esc(i.path)} - ${esc(i.msg)}</div>`).join("")}`}
function speedComparable(s){const out={phaseOffset:[...s.phaseOffset],channelAmplitude:[...s.channelAmplitude]};speedFields.forEach(f=>{if(!f.k.startsWith("phase")&&!f.k.startsWith("gain"))out[f.k]=s[f.k]});return out}
function settingsComparable(data){const g={};globalFields().forEach(f=>{g[f.k]=data.global[f.k]});return{global:g,speeds:data.speeds.map(speedComparable)}}
function currentSettings(save=false){captureSpeedTab();const g={};globalFields().forEach(f=>{g[f.k]=fieldValue("global",f)});return{save,global:g,speeds:settingsData.speeds}}
function networkComparableFromConfig(c){const out={};networkFields.forEach(f=>{if(f.k!=="password"&&f.k!=="apPassword")out[f.k]=c[f.k]});out.passwordSet=!!c.passwordSet;out.apPasswordSet=!!c.apPasswordSet;return out}
function currentNetworkComparable(){const out=gatherNetwork(),station=$(inputId("network","password"))?.value||"",ap=$(inputId("network","apPassword"))?.value||"";delete out.password;delete out.apPassword;delete out.clearPassword;delete out.clearApPassword;out.passwordSet=station?true:$('clearStationPassword')?.checked?false:!!baselineNetwork?.passwordSet;out.apPasswordSet=ap?true:$('clearApPassword')?.checked?false:!!baselineNetwork?.apPasswordSet;return out}
function updateSettingsDirty(){const box=$("settingsDirty");if(!box||!baselineSettings||!settingsData){return}const d=diffs(baselineSettings,settingsComparable(currentSettings(false)));if(!d.length){box.classList.add("hide");box.textContent="";return}const safety=d.filter(x=>isSafetyPath(x.path)).map(x=>pathLabel(x.path));box.classList.remove("hide");box.innerHTML=`<strong>${d.length} unsaved setting ${d.length===1?"change":"changes"}.</strong>${safety.length?`<br>Safety-related changes: ${esc([...new Set(safety)].slice(0,8).join(", "))}`:""}`}
function updateNetworkDirty(){const box=$("networkDirty");if(!box||!baselineNetwork||!networkData)return;const d=diffs(baselineNetwork,currentNetworkComparable());if(!d.length){box.classList.add("hide");box.textContent="";return}box.classList.remove("hide");box.innerHTML=`<strong>${d.length} unsaved network ${d.length===1?"change":"changes"}.</strong>`}
function wireForm(root,fn){root.querySelectorAll("input,select,textarea").forEach(el=>{el.oninput=fn;el.onchange=fn})}
function renderSettings(){if(!settingsData)return;const root=$("globalSettings"),nav=$("settingsNav");root.innerHTML="";nav.innerHTML="";globalGroups.forEach(([title,fields],index)=>{const p=document.createElement("fieldset"),id=`setting-group-${index}`;p.className="panel";p.id=id;p.innerHTML=`<legend>${esc(title)}</legend>`;for(const f of fields)p.appendChild(makeField("global",f,settingsData.global[f.k]));root.appendChild(p);const a=document.createElement("a");a.href=`#${id}`;a.textContent=title;nav.appendChild(a)});const speedLink=document.createElement("a");speedLink.href="#speed-settings-section";speedLink.textContent="Speed settings";nav.appendChild(speedLink);renderSpeedSettings();wireForm($("settings"),()=>{validateSettingsForm(false);updateSettingsDirty()});updateSettingsDirty();filterSettings();setLockedUI()}
function filterSettings(){const q=($("settingsSearch")?.value||"").trim().toLowerCase();document.querySelectorAll("#settings .field[data-search]").forEach(el=>el.classList.toggle("hide",q&&!el.dataset.search.includes(q)));document.querySelectorAll("#settings fieldset.panel").forEach(p=>{const visible=[...p.querySelectorAll(".field")].some(f=>!f.classList.contains("hide"));p.classList.toggle("hide",q&&!visible)})}
function reviewSettingsChanges(){if(!baselineSettings||!settingsData)return "";const d=diffs(baselineSettings,settingsComparable(currentSettings(false)));const text=d.length?d.map(x=>`${isSafetyPath(x.path)?"[SAFETY] ":""}${pathLabel(x.path)}: ${displayValue(x.path,x.from)} -> ${displayValue(x.path,x.to)}`).join("\n"):"No pending setting changes.";const box=$("settingsReview");if(box){box.classList.remove("hide");box.textContent=text}return text}
function captureSpeedTab(){if(!settingsData||!$("speedSettings").children.length)return;const s=settingsData.speeds[speedTab];for(const f of speedFields){if(f.k.startsWith("phase"))s.phaseOffset[Number(f.k.slice(5))]=fieldValue("speed",f,speedTab);else if(f.k.startsWith("gain"))s.channelAmplitude[Number(f.k.slice(4))]=fieldValue("speed",f,speedTab);else s[f.k]=fieldValue("speed",f,speedTab)}}
function renderSpeedSettings(){if(!settingsData)return;if(!is78Enabled()&&speedTab===2)speedTab=0;document.querySelectorAll("[data-speed-tab]").forEach(b=>{const selected=Number(b.dataset.speedTab)===speedTab;b.setAttribute("aria-selected",String(selected));b.tabIndex=selected?0:-1});const root=$("speedSettings");root.innerHTML="";const speed=settingsData.speeds[speedTab];for(const [title,fields] of fieldGroups(speedFields,speedFieldGroups))appendFieldGroup(root,`${speedNames[speedTab]} ${title}`,fields,"speed",speed,speedTab);wireForm($("settings"),()=>{validateSettingsForm(false);updateSettingsDirty()});updateSettingsDirty();filterSettings();sync78Controls(authState&&authState.required&&!authState.unlocked)}
async function loadSchema(){const s=await api("/api/schema");speedNames=s.speedNames||speedNames;options=s.options||{};globalGroups=s.globalGroups||[];speedFields=s.speedFields||[];networkFields=s.networkFields||[]}
async function loadSettings(){settingsData=await api("/api/settings");baselineSettings=settingsComparable(settingsData);renderSettings();renderCalibrationTools()}
async function applySettings(save){if(!validateSettingsForm(true)){setLive("Fix setting errors before applying");return}const changes=baselineSettings?diffs(baselineSettings,settingsComparable(currentSettings(false))):[],deferred=changes.filter(x=>{const p=x.path.split(".");return applyTimingForKey(p[0]==="speeds"?p[2]:p[1])!=="Applies immediately"});if(save){const review=reviewSettingsChanges();if(review&&review!=="No pending setting changes."&&!confirm(`Save these changes?\n\n${review.slice(0,1200)}`))return}settingsData=await api("/api/settings",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(currentSettings(save))});baselineSettings=settingsComparable(settingsData);renderSettings();addEvent(save?"Settings saved":"Settings applied");const base=save?"Settings saved":"Settings applied";setLive(deferred.length?`${base}. ${deferred.length} change${deferred.length===1?"":"s"} will take effect on the next motor or relay transition.`:base)}
function speedSelect(id){return `<select id="${id}">${speedNames.map((n,i)=>`<option value="${i}"${i===2&&!is78Enabled()?" hidden":""}>${n}</option>`).join("")}</select>`}
function renderCalStepper(){const names=["Frequency","Phase","Kick","Brake","Amplitude"],stepper=$("calStepper");if(!stepper)return;stepper.innerHTML=names.map((n,i)=>`<button data-cal-step="${i}" aria-current="${i===activeCalStep?"step":"false"}"><span class="ico" aria-hidden="true">${i+1}</span>${n}</button>`).join("");stepper.querySelectorAll("[data-cal-step]").forEach(b=>b.onclick=()=>{activeCalStep=Number(b.dataset.calStep);renderCalStepper();document.querySelectorAll("#calibrationTools .cal-card").forEach((p,i)=>p.classList.toggle("active-cal",i===activeCalStep))})}
function renderCalibrationTools(){if(!settingsData)return;const root=$("calibrationTools");if(!root)return;root.innerHTML=`<div class="panel cal-card"><h2>Speed frequency</h2><div class="field"><label for="calSpeed">Speed</label>${speedSelect("calSpeed")}</div><div class="field"><label for="calFreq">Frequency Hz</label><input id="calFreq" type="number" min="10" max="1500" step="0.1"></div><div class="button-row"><button data-cal="frequency">Apply</button><button data-cal="frequencySave" class="primary">Save</button></div></div><div class="panel cal-card"><h2>Phase offsets</h2><div class="field"><label for="calPhaseSpeed">Speed</label>${speedSelect("calPhaseSpeed")}</div>${[1,2,3,4].map(i=>`<div class="field"><label for="calPhase${i}">Phase ${i} degrees</label><input id="calPhase${i}" type="number" min="-360" max="360" step="0.1"></div>`).join("")}<div class="button-row"><button data-cal="phase">Apply</button><button data-cal="phaseSave" class="primary">Save</button></div></div><div class="panel cal-card"><h2>Startup kick</h2><div class="field"><label for="calKickSpeed">Speed</label>${speedSelect("calKickSpeed")}</div><div class="field"><label for="calKick">Kick multiplier</label><input id="calKick" type="number" min="1" max="4" step="1"></div><div class="field"><label for="calKickDur">Kick duration sec</label><input id="calKickDur" type="number" min="0" max="15" step="1"></div><div class="field"><label for="calKickRamp">Kick ramp sec</label><input id="calKickRamp" type="number" min="0" max="15" step="0.1"></div><div class="button-row"><button data-cal="kick">Apply</button><button data-cal="kickSave" class="primary">Save</button></div></div><div class="panel cal-card"><h2>Braking</h2><div class="field"><label for="calBrakeMode">Brake mode</label><select id="calBrakeMode">${(options.brakeMode||[]).map(([v,l])=>`<option value="${v}">${esc(l)}</option>`).join("")}</select></div><div class="field"><label for="calBrakeDur">Duration sec</label><input id="calBrakeDur" type="number" min="0" max="10" step="0.1"></div><div class="field"><label for="calBrakeStart">Start frequency Hz</label><input id="calBrakeStart" type="number" min="10" max="200" step="1"></div><div class="field"><label for="calBrakeStop">Stop frequency Hz</label><input id="calBrakeStop" type="number" min="0" max="50" step="1"></div><div class="button-row"><button data-cal="brake">Apply</button><button data-cal="brakeSave" class="primary">Save</button></div></div><div class="panel cal-card"><h2>Amplitude</h2><div class="field"><label for="calAmpSpeed">Speed</label>${speedSelect("calAmpSpeed")}</div><div class="field"><label for="calMaxAmp">Global maximum amplitude percent</label><input id="calMaxAmp" type="number" min="0" max="100" step="1"></div><div class="field"><label for="calRedAmp">Reduced amplitude percent</label><input id="calRedAmp" type="number" min="10" max="100" step="1"></div><div class="button-row"><button data-cal="amp">Apply</button><button data-cal="ampSave" class="primary">Save</button></div></div>`;if(activeCalStep>4)activeCalStep=0;document.querySelectorAll("#calibrationTools .cal-card").forEach((p,i)=>p.classList.toggle("active-cal",i===activeCalStep));renderCalStepper();document.querySelectorAll("[data-cal]").forEach(b=>b.onclick=()=>applyCalibration(b.dataset.cal));fillCalibration()}
function fillCalibration(){if(!settingsData)return;const g=settingsData.global;["calSpeed","calPhaseSpeed","calKickSpeed","calAmpSpeed"].forEach(id=>{$(id).onchange=fillCalibration});const fs=Number($("calSpeed").value||0),ps=Number($("calPhaseSpeed").value||0),ks=Number($("calKickSpeed").value||0),as=Number($("calAmpSpeed").value||0);$("calFreq").value=settingsData.speeds[fs].frequency;$("calPhase1").value=settingsData.speeds[ps].phaseOffset[0];$("calPhase2").value=settingsData.speeds[ps].phaseOffset[1];$("calPhase3").value=settingsData.speeds[ps].phaseOffset[2];$("calPhase4").value=settingsData.speeds[ps].phaseOffset[3];$("calKick").value=settingsData.speeds[ks].startupKick;$("calKickDur").value=settingsData.speeds[ks].startupKickDuration;$("calKickRamp").value=settingsData.speeds[ks].startupKickRampDuration;$("calBrakeMode").value=g.brakeMode;$("calBrakeDur").value=g.brakeDuration;$("calBrakeStart").value=g.brakeStartFreq;$("calBrakeStop").value=g.brakeStopFreq;$("calMaxAmp").value=g.maxAmplitude;$("calRedAmp").value=settingsData.speeds[as].reducedAmplitude}
async function applyCalibration(kind){const save=kind.endsWith("Save");kind=kind.replace("Save","");if(kind==="frequency"){settingsData.speeds[Number($("calSpeed").value)].frequency=Number($("calFreq").value)}else if(kind==="phase"){const s=settingsData.speeds[Number($("calPhaseSpeed").value)];for(let i=0;i<4;i++)s.phaseOffset[i]=Number($(`calPhase${i+1}`).value)}else if(kind==="kick"){const s=settingsData.speeds[Number($("calKickSpeed").value)];s.startupKick=Number($("calKick").value);s.startupKickDuration=Number($("calKickDur").value);s.startupKickRampDuration=Number($("calKickRamp").value)}else if(kind==="brake"){const g=settingsData.global;g.brakeMode=Number($("calBrakeMode").value);g.brakeDuration=Number($("calBrakeDur").value);g.brakeStartFreq=Number($("calBrakeStart").value);g.brakeStopFreq=Number($("calBrakeStop").value)}else if(kind==="amp"){settingsData.global.maxAmplitude=Number($("calMaxAmp").value);settingsData.speeds[Number($("calAmpSpeed").value)].reducedAmplitude=Number($("calRedAmp").value)}renderSettings();await applySettings(save);renderCalibrationTools();addEvent(`Calibration ${kind} ${save?"saved":"applied"}`)}
function renderNetwork(){if(!networkData)return;const standby=networkData.standbyModeText||optionLabel("standbyMode",networkData.config?.standbyMode??0),ecoNote=networkData.ecoStandbySuspended?" (Wi-Fi suspended)":"";$("networkStatus").innerHTML=`<div class="notice"><strong>${esc(networkData.status)}</strong><br>Address: ${esc(networkData.ip||"none")}<br>Mode: ${esc(networkData.modeText)}<br>Standby: ${esc(standby)}${ecoNote}<br>SSID: ${esc(networkData.ssid||"none")}${networkData.config?.hiddenSsid?" (hidden)":""}<br>Clients: ${networkData.clients}<br>Device lock: ${networkData.config?.deviceLockEnabled?"on":"off"}</div>`;$("networkLine").textContent=networkData.available?`${networkData.status} ${networkData.ip||""}`:"No Wi-Fi support";const root=$("networkForm");root.innerHTML="";for(const [title,fields] of fieldGroups(networkFields,networkFieldGroups))appendFieldGroup(root,title,fields,"network",networkData.config);const clearStation=$("clearStationPassword"),clearAp=$("clearApPassword"),station=$(inputId("network","password")),ap=$(inputId("network","apPassword"));clearStation.checked=false;clearAp.checked=false;clearStation.disabled=!networkData.config.passwordSet;clearAp.disabled=!networkData.config.apPasswordSet;station.oninput=()=>{if(station.value)clearStation.checked=false;validateNetworkForm(false);updateNetworkDirty()};ap.oninput=()=>{if(ap.value)clearAp.checked=false;validateNetworkForm(false);updateNetworkDirty()};clearStation.onchange=()=>{if(clearStation.checked)station.value="";updateNetworkDirty()};clearAp.onchange=()=>{if(clearAp.checked)ap.value="";updateNetworkDirty()};wireForm(root,()=>{validateNetworkForm(false);updateNetworkDirty()});updateNetworkDirty();setLockedUI()}
async function loadNetwork(){networkData=await api("/api/network");deviceHomePage=Number(networkData.config.webHomePage)||0;baselineNetwork=networkComparableFromConfig(networkData.config);renderNetwork();applyDeviceHomePicker()}
function gatherNetwork(){const out={};for(const f of networkFields){const v=fieldValue("network",f);if((f.k==="password"||f.k==="apPassword")&&v==="")continue;out[f.k]=v}if($("clearStationPassword")?.checked)out.clearPassword=true;if($("clearApPassword")?.checked)out.clearApPassword=true;return out}
async function saveNetwork(){if(!validateNetworkForm(true)){setLive("Fix network errors before saving");return}const body=gatherNetwork(),before=Number(networkData?.config?.standbyMode??0),after=Number(body.standbyMode??before),ecoStandbyNow=after===1&&isStandbyActive();if(before!==after){const msg=after===1?"Switch to Eco standby? Wi-Fi will turn off whenever the controller enters standby, so the web UI cannot wake it until you use the device controls.":"Switch to Network standby? Wi-Fi will stay connected while the controller is in standby.";if(!confirm(msg))return}networkData=await api("/api/network",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)});baselineNetwork=networkComparableFromConfig(networkData.config);renderNetwork();addEvent("Network saved");if(ecoStandbyNow){setLive("Eco standby saved. Wake from the device controls to reconnect Wi-Fi.");return}if(networkData.restarting){setLive("Network saved. Reconnect after the network restarts.");return}await loadAuth();setLive("Network saved")}
async function scanNetworks(start=true){const box=$("scanResults");box.textContent="Scanning";let data=await api(`/api/network/scan${start?"?start=1":""}`);if(data.scanning){setTimeout(()=>scanNetworks(false).catch(e=>box.textContent=e.message),1200);return}box.innerHTML=`<h2>Networks</h2>${data.networks.map(n=>`<button data-ssid="${esc(n.ssid)}">${esc(n.ssid||"(hidden)")} (${n.rssi} dBm, channel ${n.channel})</button>`).join(" ")||"No networks found"}`;box.querySelectorAll("[data-ssid]").forEach(b=>b.onclick=()=>{if(!b.dataset.ssid)return;$(inputId("network","ssid")).value=b.dataset.ssid;const hidden=$(inputId("network","hiddenSsid"));if(hidden)hidden.checked=false;updateNetworkDirty()})}
function pushTelemetry(){if(!statusData)return;const m=statusData.motor,cl=m.closedLoop||{};telemetry.push({t:Date.now(),f:m.frequency,p:m.pitch,a:statusData.amp.enabled?statusData.amp.temperatureC:null,rpm:cl.compiled&&cl.signalValid?cl.filteredRpm:null,mp:m.motionProgress*100});if(telemetry.length>MAX_TELEMETRY)telemetry.shift()}
function closedLoopStatusText(cl){
if(!cl||!cl.compiled)return "not compiled";
if(!cl.enabled)return "off";
const mode=optionLabel("closedLoopControlMode",cl.controlMode),pitchMode=optionLabel("closedLoopPitchTargetMode",cl.pitchTargetMode),rpm=cl.signalValid?`${Number(cl.filteredRpm||0).toFixed(3)} RPM`:"no signal",state=cl.active?(cl.locked?"locked":"active"):"idle";
const target=`target ${Number(cl.targetRpm||0).toFixed(3)} RPM (${pitchMode})`;
const pitchOffset=Number(cl.pitchOffsetRpm||0);
const flags=[Math.abs(pitchOffset)>0.0005?`pitch ${pitchOffset>=0?"+":""}${pitchOffset.toFixed(3)} RPM`:"",cl.saturated?"saturated":"",cl.ampRecoveryActive?"amplitude recovery":"",cl.setup&&cl.setup.active?"setup active":"",cl.tuning&&cl.tuning.active?`tune ${cl.tuning.stepName}`:""].filter(Boolean).join(", ");
return `${mode}: ${rpm}, ${target}, ${state}, correction ${Number(cl.correctionHz||0).toFixed(3)} Hz${flags?`, ${flags}`:""}`}
function closedLoopTileHtml(cl){if(!cl||!cl.compiled)return "";const main=!cl.enabled?"Off":cl.signalValid?`${Number(cl.filteredRpm||0).toFixed(3)} RPM`:"No signal",mode=optionLabel("closedLoopControlMode",cl.controlMode),detail=!cl.enabled?"feedback disabled":`${mode}, ${cl.active?(cl.locked?"locked":"active"):"idle"}, ${Number(cl.correctionHz||0).toFixed(3)} Hz`;return `<div class="dash-tile"><span>Closed loop</span><strong>${esc(main)}</strong><span>${esc(detail)}</span></div>`}
function telemetryHtml(){const a=statusData.amp.enabled?`${statusData.amp.temperatureC.toFixed(1)} C, ${statusData.amp.state}`:"not enabled",clText=closedLoopStatusText(statusData.motor.closedLoop);return `<div class="telemetry-grid"><div><div class="legend" aria-label="Telemetry series"><label><input type="checkbox" data-series="frequency"${telemetrySeries.frequency?" checked":""}> Frequency</label><label><input type="checkbox" data-series="pitch"${telemetrySeries.pitch?" checked":""}> Pitch</label><label><input type="checkbox" data-series="amp"${telemetrySeries.amp?" checked":""}> Amp temp</label><label><input type="checkbox" data-series="rpm"${telemetrySeries.rpm?" checked":""}> Measured RPM</label></div><canvas class="chart" id="telemetryChart" width="720" height="240" role="img" aria-label="Live telemetry chart"></canvas></div><div id="telemetryReadout"><h3>Live telemetry</h3><p>Frequency: ${statusData.motor.frequency.toFixed(2)} Hz</p><p>Pitch: ${statusData.motor.pitch.toFixed(2)} percent</p><p>Motion progress: ${Math.round(statusData.motor.motionProgress*100)} percent</p><p>Closed loop: ${esc(clText)}</p><p>Amplifier: ${esc(a)}</p></div></div>`}
function drawSeries(ctx,vals,color,min,max){if(vals.length<2)return;const w=720,h=220,pad=28,range=Math.max(max-min,0.001);ctx.strokeStyle=color;ctx.lineWidth=2;ctx.beginPath();vals.forEach((v,i)=>{const x=pad+i*(w-pad*2)/(vals.length-1),y=h-pad-((v-min)/range)*(h-pad*2);if(i===0)ctx.moveTo(x,y);else ctx.lineTo(x,y)});ctx.stroke()}
function drawTelemetry(){const c=$("telemetryChart");if(!c||!telemetry.length)return;document.querySelectorAll("[data-series]").forEach(el=>el.onchange=()=>{telemetrySeries[el.dataset.series]=el.checked;drawTelemetry()});const ctx=c.getContext("2d"),style=getComputedStyle(document.body),w=720,h=240,pad=32;ctx.clearRect(0,0,w,h);ctx.strokeStyle=style.getPropertyValue("--line");ctx.lineWidth=1;for(let i=0;i<=4;i++){const y=20+i*42;ctx.beginPath();ctx.moveTo(pad,y);ctx.lineTo(w-pad,y);ctx.stroke()}for(let i=0;i<=6;i++){const x=pad+i*(w-pad*2)/6;ctx.beginPath();ctx.moveTo(x,20);ctx.lineTo(x,188);ctx.stroke()}ctx.strokeRect(pad,20,w-pad*2,168);ctx.fillStyle=style.getPropertyValue("--muted");ctx.fillText("newer",w-pad-38,214);ctx.fillText("older",pad,214);const f=telemetry.map(x=>x.f),p=telemetry.map(x=>x.p),a=telemetry.filter(x=>x.a!==null).map(x=>x.a),rpm=telemetry.filter(x=>x.rpm!==null).map(x=>x.rpm);if(telemetrySeries.frequency)drawSeries(ctx,f,style.getPropertyValue("--accent"),Math.min(...f),Math.max(...f));if(telemetrySeries.pitch)drawSeries(ctx,p,style.getPropertyValue("--good"),-50,50);if(telemetrySeries.amp&&a.length)drawSeries(ctx,a,style.getPropertyValue("--warn"),20,90);if(telemetrySeries.rpm&&rpm.length)drawSeries(ctx,rpm,style.getPropertyValue("--danger"),0,120);let lx=pad;[["frequency","Frequency","--accent"],["pitch","Pitch","--good"],["amp","Amp temp","--warn"],["rpm","Measured RPM","--danger"]].forEach(([k,l,cvar])=>{if(!telemetrySeries[k])return;ctx.fillStyle=style.getPropertyValue(cvar);ctx.fillRect(lx,222,12,4);ctx.fillStyle=style.getPropertyValue("--muted");ctx.fillText(l,lx+16,228);lx+=k==="rpm"?130:95})}
function bytesText(v){v=Number(v||0);return v>=1048576?(v/1048576).toFixed(1)+" MB":Math.round(v/1024)+" KB"}
function pctText(used,total){used=Number(used||0);total=Number(total||0);return total?Math.round(used*100/total)+"%":"0%"}
function dashboardOptionEnabled(mode){const g=settingsData?.global||{};if(mode==="cpu")return g.showCpuDashboard!==false;if(mode==="memory")return g.showMemoryDashboard!==false;if(mode==="flash")return g.showFlashDashboard!==false;return true}
function syncDashboardModeButtons(){document.querySelectorAll("[data-mode]").forEach(b=>{const on=dashboardOptionEnabled(b.dataset.mode);b.hidden=!on;if(!on&&dashboardMode===b.dataset.mode)dashboardMode="standard"});document.querySelectorAll("[data-mode]").forEach(b=>b.setAttribute("aria-pressed",String(b.dataset.mode===dashboardMode)))}
function systemDashboardHtml(mode){const s=statusData.system||{},cpu=s.cpu||{},mem=s.memory||{},flash=s.flash||{};if(mode==="cpu")return `<h2>CPU</h2><div class="dash-grid"><div class="dash-tile"><span>Core 0</span><strong>${Number(cpu.core0Percent||0).toFixed(0)}%</strong></div><div class="dash-tile"><span>Waveform core</span><strong>${Number(cpu.waveformPercent||0).toFixed(0)}%</strong></div></div>`;if(mode==="memory")return `<h2>Memory</h2><div class="dash-grid"><div class="dash-tile"><span>Heap used</span><strong>${bytesText(mem.heapUsedBytes)}</strong><div class="progress"><i style="width:${pctText(mem.heapUsedBytes,mem.heapTotalBytes)}"></i></div></div><div class="dash-tile"><span>Heap free</span><strong>${bytesText(mem.heapFreeBytes)}</strong></div><div class="dash-tile"><span>PSRAM used</span><strong>${bytesText(mem.psramUsedBytes)}</strong></div><div class="dash-tile"><span>PSRAM free</span><strong>${bytesText(mem.psramFreeBytes)}</strong></div></div>`;return `<h2>Flash</h2><div class="dash-grid"><div class="dash-tile"><span>Flash total</span><strong>${bytesText(flash.totalBytes)}</strong></div><div class="dash-tile"><span>Sketch</span><strong>${bytesText(flash.sketchUsedBytes)} / ${bytesText(flash.sketchCapacityBytes)}</strong><div class="progress"><i style="width:${pctText(flash.sketchUsedBytes,flash.sketchCapacityBytes)}"></i></div></div><div class="dash-tile"><span>Filesystem</span><strong>${flash.filesystemMounted?`${bytesText(flash.filesystemUsedBytes)} / ${bytesText(flash.filesystemTotalBytes)}`:"not mounted"}</strong><div class="progress"><i style="width:${pctText(flash.filesystemUsedBytes,flash.filesystemTotalBytes)}"></i></div></div></div>`}
function renderDashboard(){if(!statusData||currentTab!=="dashboard")return;syncDashboardModeButtons();const b=$("dashboardBody");if(b.contains(document.activeElement))return;const m=statusData.motor,amp=statusData.amp.enabled?`${statusData.amp.temperatureC.toFixed(1)} C`:"Off",cls=statusClass(m.state),motion=Math.round(m.motionProgress*100),name=speedNames[m.speed]||m.speedName||"-";const hero=`<div class="drive-hero"><div class="drive-primary"><div class="platter" aria-hidden="true"></div><div><span class="status-chip ${cls}">${esc(m.state)}</span><div class="drive-speed">${esc(name)}</div><span class="net">Selected speed</span></div></div><div class="drive-readouts"><div class="readout"><span>Frequency</span><strong>${m.frequency.toFixed(2)} Hz</strong></div><div class="readout"><span>Pitch</span><strong>${m.pitch.toFixed(2)}%</strong></div><div class="readout"><span>Motion</span><strong>${motion}%</strong></div><div class="readout"><span>Amplifier</span><strong>${esc(amp)}</strong></div></div></div>`;const clTile=closedLoopTileHtml(m.closedLoop);if(["cpu","memory","flash"].includes(dashboardMode)){b.innerHTML=systemDashboardHtml(dashboardMode);return}if(dashboardMode==="dim"){b.innerHTML=hero;return}if(dashboardMode==="stats"){b.innerHTML=`${hero}<h2>Runtime and telemetry</h2><div class="dash-grid"><div class="dash-tile"><span>Session</span><strong>${statusData.runtime.session}s</strong></div><div class="dash-tile"><span>Total</span><strong>${statusData.runtime.total}s</strong></div>${clTile}</div>${telemetryHtml()}`;drawTelemetry();return}if(dashboardMode==="scope"){b.innerHTML=`${hero}<h2>Phase scope</h2><canvas class="scope" id="scopeCanvas" width="180" height="180" role="img" aria-label="Phase A and B position; numeric values follow"></canvas><p>Phase A: ${statusData.scope.a}, Phase B: ${statusData.scope.b}</p>${telemetryHtml()}`;const c=$("scopeCanvas"),x=c.getContext("2d"),style=getComputedStyle(document.body);x.clearRect(0,0,180,180);x.strokeStyle=style.getPropertyValue("--line");x.strokeRect(20,20,140,140);x.fillStyle=style.getPropertyValue("--accent");x.beginPath();x.arc(90+statusData.scope.a/8,90-statusData.scope.b/8,5,0,Math.PI*2);x.fill();drawTelemetry();return}b.innerHTML=`${hero}${clTile?`<div class="dash-grid">${clTile}</div>`:""}${telemetryHtml()}`;drawTelemetry()}
function renderStatus(){if(!statusData)return;const m=statusData.motor,ampText=statusData.amp.enabled?(statusData.amp.thermalOk?"OK":"TRIPPED"):"Off",name=speedNames[m.speed]||m.speedName||"-";if(lastState&&lastState!==m.state)addEvent(`Motor state ${m.state}`);if(lastSpeed>=0&&lastSpeed!==m.speed)addEvent(`Speed ${name}`);if(lastAmpState&&lastAmpState!==ampText)addEvent(`Amplifier ${ampText}`);lastState=m.state;lastSpeed=m.speed;lastAmpState=ampText;$("state").textContent=m.state;$("speed").textContent=name;$("frequency").textContent=m.frequency.toFixed(2)+" Hz";$("pitch").textContent=m.pitch.toFixed(2)+"%";$("ampState").textContent=ampText;$("safetyState").textContent=m.state;$("safetyDetail").textContent=`${name} · ${m.frequency.toFixed(2)} Hz · pitch ${m.pitch.toFixed(2)}%`;const cls=statusClass(m.state);$("state").closest(".metric").className=`metric ${cls}`;$("speed").closest(".metric").className=`metric ${m.running?"ok":"warn"}`;$("frequency").closest(".metric").className=`metric ${m.speedRamping?"warn":m.running?"ok":""}`;$("pitch").closest(".metric").className=`metric ${Math.abs(m.pitch)>0.01?"warn":""}`;$("ampState").closest(".metric").className=`metric ${ampText==="TRIPPED"?"bad":ampText==="OK"?"ok":""}`;if($("simplePitch")&&document.activeElement!==$("simplePitch"))$("simplePitch").value=m.pitch.toFixed(1);pushTelemetry();renderDashboard();renderBench();setLockedUI()}
function renderPowerStage(){if(!statusData||currentTab!=="powerstage")return;const root=$("powerStageBody"),m=statusData.motor,o=m.output||{},metrics=o.metrics||{},count=Math.max(1,Math.min(4,Number(settingsData?.global?.phaseMode||o.channels?.length||3))),channels=(o.channels||[]).slice(0,count),cx=120,cy=120,r=82;const colours=["var(--accent)","var(--good)","var(--warn)","var(--danger)"];let svg=`<svg viewBox="0 0 240 240" role="img" aria-label="Applied phase vectors" style="width:min(100%,24rem);height:auto"><circle cx="${cx}" cy="${cy}" r="${r}" fill="none" stroke="var(--line)"/>`;channels.forEach((c,i)=>{const a=Number(c.appliedPhase||0)*Math.PI/180,len=r*Math.max(.1,Number(c.appliedGain||100)/150),x=cx+Math.cos(a)*len,y=cy-Math.sin(a)*len;svg+=`<line x1="${cx}" y1="${cy}" x2="${x.toFixed(1)}" y2="${y.toFixed(1)}" stroke="${colours[i]}" stroke-width="4"/><text x="${x.toFixed(1)}" y="${y.toFixed(1)}" fill="var(--text)">${String.fromCharCode(65+i)}</text>`});svg+="</svg>";const rows=channels.map((c,i)=>`<tr><th>${String.fromCharCode(65+i)}</th><td>${Number(c.targetPhase||0).toFixed(1)}°</td><td>${Number(c.appliedPhase||0).toFixed(1)}°</td><td>${Number(c.targetGain||0)}%</td><td>${Number(c.appliedGain||0).toFixed(1)}%</td><td>${Number(c.headroom||0).toFixed(1)}%</td><td>${Number(c.clippingCount||0)}</td></tr>`).join("");const fault=o.lastFault||{};root.innerHTML=`<div class="panel section-head"><h2>Power stage</h2><p><span class="status-chip ${m.driverFault?"bad":m.driverEnabled?"ok":"warn"}">${esc(o.state||m.outputBackend)}</span> ${esc(m.outputBackend||"")}</p></div><div class="settings-grid"><div class="panel"><h3>Phase vectors</h3>${svg}</div><div class="panel"><h3>Lifecycle counters</h3><p>Successful enables: ${Number(metrics.successfulEnables||0)} / ${Number(metrics.enableAttempts||0)}</p><p>Faults: ${Number(metrics.faultCount||0)} total, ${Number(metrics.wakeFaultCount||0)} during wake, ${Number(metrics.runningFaultCount||0)} while running.</p></div></div><div class="panel"><h3>Live modulation</h3><div style="overflow:auto"><table><thead><tr><th>Channel</th><th>Target phase</th><th>Applied phase</th><th>Target gain</th><th>Applied gain</th><th>Headroom</th><th>Clips</th></tr></thead><tbody>${rows}</tbody></table></div></div><div class="panel"><h3>Last driver fault</h3><p>${fault.valid?`At ${Number(fault.timestampMs)} ms; origin state ${Number(fault.originState)}, motor state ${Number(fault.motorState)}, speed ${Number(fault.speed)}, ${Number(fault.frequencyHz||0).toFixed(2)} Hz, waveform buffer ${Number(fault.bufferFillCount||0)}.`:"No driver fault snapshot recorded this boot."}</p></div>`}
function adaptOutputStatus(){
if(!statusData)return;
const bridge=String(statusData.motor?.outputBackend||"").toLowerCase().includes("bridge"),label=bridge?"Driver status":"Output status";
tabNames.powerstage=label;
const tab=$("tabPowerStage");if(tab)tab.textContent=label;
if(currentTab!=="powerstage")return;
const root=$("powerStageBody"),heading=root?.querySelector(".section-head h2"),summary=root?.querySelector(".section-head p");
if(heading)heading.textContent=label;
if(!bridge&&summary)summary.textContent=statusData.motor.outputBackend||"Linear output";
if(!bridge&&root){
[...root.querySelectorAll(".panel")].forEach(panel=>{const title=panel.querySelector("h3")?.textContent;if(title==="Lifecycle counters"||title==="Last driver fault")panel.remove()});
}
}
async function loadStatus(){statusData=await api("/api/status");renderStatus();renderPowerStage();adaptOutputStatus()}
function startStatusStream(){if(!("EventSource" in window)){setInterval(loadStatus,1000);return}let fallback=false;const es=new EventSource("/api/events");es.addEventListener("status",e=>{try{statusData=JSON.parse(e.data);renderStatus();renderPowerStage();adaptOutputStatus()}catch(err){}});es.onerror=()=>{if(!fallback&&!telemetry.length){fallback=true;es.close();setInterval(loadStatus,1000)}}}
async function setSpeedControl(speed){if(Number(speed)===2&&!is78Enabled()){const msg=disabled78Message();alert(msg);setLive(msg);return}await control("setSpeed",{speed:Number(speed)})}
async function control(action,extra={}){const enteringEcoStandby=action==="toggleStandby"&&isEcoStandbyMode()&&!isStandbyActive();const result=await api("/api/control",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(Object.assign({action},extra))});addEvent(`Command ${action}`);if(result.calibration?.message)setLive(result.calibration.message);if(enteringEcoStandby){if(statusData&&statusData.motor){statusData.motor.standby=true;statusData.motor.state="STANDBY";statusData.motor.running=false}setLive("Eco standby active. Wake from the device controls to reconnect Wi-Fi.");renderStatus();return result}await loadStatus();return result}
function currentPresetShape(){const g=settingsComparable(currentSettings(false)).global,out={pm:g.phaseMode,top:g.motorTopology,phSlew:g.phaseSlewDegreesPerSecond,gainSlew:g.gainSlewPercentPerSecond,maxAmp:g.maxAmplitude,ssCurve:g.softStartCurve,smooth:g.smoothSwitching,swDur:g.switchRampDuration,ramp:g.rampType,vfBlend:g.vfBlend,vfLF:g.vfLowFreq,vfLL:g.vfLowLevel,vfMF:g.vfMidFreq,vfML:g.vfMidLevel,vfBase:g.vfBaseFreq,brkMd:g.brakeMode,brkDur:g.brakeDuration,brkPG:g.brakePulseGap,brkSF:g.brakeStartFreq,brkStF:g.brakeStopFreq,brkCut:g.softStopCutoff,speeds:settingsData.speeds.map(s=>({f:s.frequency,minF:s.minFrequency,maxF:s.maxFrequency,ph:[...s.phaseOffset],gain:[...s.channelAmplitude],ssD:s.softStartDuration,rAmp:s.reducedAmplitude,aDly:s.amplitudeDelay,kick:s.startupKick,kDur:s.startupKickDuration,kRmp:s.startupKickRampDuration,fTyp:s.filterType,iir:s.iirAlpha,fir:s.firProfile}))};if(g.closedLoopEnabled!==undefined){const tune=settingsData.speeds.map(s=>({db:s.closedLoopDeadbandRpm,lock:s.closedLoopLockToleranceRpm,lockMs:s.closedLoopLockTimeMs,kp:s.closedLoopKp,ki:s.closedLoopKi,kd:s.closedLoopKd,iLim:s.closedLoopIntegralLimitHz,cLim:s.closedLoopCorrectionLimitHz,slew:s.closedLoopSlewLimitHzPerSec,rKp:s.closedLoopRampKp,rLim:s.closedLoopRampCorrectionLimitHz}));Object.assign(out,{clEn:g.closedLoopEnabled,clCtrl:g.closedLoopControlMode,clMd:g.closedLoopSensorMode,clT:[g.closedLoopTargetRpm33,g.closedLoopTargetRpm45,g.closedLoopTargetRpm78],clCpr:g.closedLoopCountsPerRev,clEdge:g.closedLoopPulseEdge,clQuad:g.closedLoopQuadratureMode,clRev:g.closedLoopReverseDirection,clDir:g.closedLoopDirectionFaultAction,clDb:g.closedLoopDebounceUs,clTo:g.closedLoopTimeoutMs,clEng:g.closedLoopEngageDelayMs,clUpd:g.closedLoopUpdateIntervalMs,clAlpha:g.closedLoopFilterAlpha,clDbnd:tune[0].db,clLock:tune[0].lock,clLockMs:tune[0].lockMs,clKp:tune[0].kp,clKi:tune[0].ki,clKd:tune[0].kd,clILim:tune[0].iLim,clCLim:tune[0].cLim,clSlew:tune[0].slew,clDrop:g.closedLoopDropoutAction,clReqSig:g.closedLoopRequireSignalBeforeEngage,clReqNear:g.closedLoopRequireNearTargetBeforeEngage,clEngTol:g.closedLoopEngageToleranceRpm,clRamp:g.closedLoopRampMode,clRampKp:tune[0].rKp,clRampLim:tune[0].rLim,clPitchMode:g.closedLoopPitchTargetMode,clTune:tune,clPitchSlew:g.closedLoopPitchSlewRpmPerSec,clPitchReset:g.closedLoopPitchResetThresholdRpm,clSatMs:g.closedLoopSaturationTimeMs,clSatAct:g.closedLoopSaturationAction,clMinRpm:g.closedLoopPlausibilityMinRpm,clMaxRpm:g.closedLoopPlausibilityMaxRpm,clPlausAct:g.closedLoopPlausibilityAction,clLockTo:g.closedLoopLockTimeoutMs,clLockAct:g.closedLoopLockTimeoutAction,clAmpRec:g.closedLoopAmpRecoveryMode,clAmpRecMs:g.closedLoopAmpRecoveryDelayMs})}return out}
function presetPathLabel(path){const names={pm:"Phase mode",maxAmp:"Maximum amplitude",ssCurve:"Soft start curve",vfBlend:"V/f blend",vfLF:"V/f low frequency",vfLL:"V/f low level",vfMF:"V/f mid frequency",vfML:"V/f mid level",vfBase:"V/f base frequency",clEn:"Closed-loop enabled",clCtrl:"Closed-loop control mode",clMd:"Closed-loop sensor mode",clCpr:"Closed-loop counts per revolution",clEdge:"Closed-loop pulse edge",clQuad:"Closed-loop quadrature decode",clRev:"Closed-loop reverse direction",clDir:"Closed-loop direction fault",clDb:"Closed-loop debounce",clTo:"Closed-loop timeout",clEng:"Closed-loop engage delay",clUpd:"Closed-loop update interval",clAlpha:"Closed-loop filter alpha",clDbnd:"Closed-loop deadband",clLock:"Closed-loop lock tolerance",clLockMs:"Closed-loop lock time",clKp:"Closed-loop Kp",clKi:"Closed-loop Ki",clKd:"Closed-loop Kd",clILim:"Closed-loop integral limit",clCLim:"Closed-loop correction limit",clSlew:"Closed-loop slew limit",clDrop:"Closed-loop dropout action",clReqSig:"Closed-loop require signal",clReqNear:"Closed-loop require near target",clEngTol:"Closed-loop engage tolerance",clRamp:"Closed-loop ramp correction",clRampKp:"Closed-loop ramp Kp",clRampLim:"Closed-loop ramp correction limit",clPitchMode:"Closed-loop pitch target mode",clPitchSlew:"Closed-loop pitch target slew",clPitchReset:"Closed-loop pitch reset threshold",clSatMs:"Closed-loop saturation time",clSatAct:"Closed-loop saturation action",clMinRpm:"Closed-loop minimum plausible RPM",clMaxRpm:"Closed-loop maximum plausible RPM",clPlausAct:"Closed-loop plausibility action",clLockTo:"Closed-loop lock timeout",clLockAct:"Closed-loop lock timeout action",clAmpRec:"Closed-loop amplitude recovery",clAmpRecMs:"Closed-loop amplitude recovery delay",brkMd:"Brake mode",brkDur:"Brake duration",brkPG:"Brake pulse gap",brkSF:"Brake start frequency",brkStF:"Brake stop frequency",brkCut:"Soft stop cutoff",f:"Frequency",minF:"Minimum frequency",maxF:"Maximum frequency",ssD:"Soft start duration",rAmp:"Reduced amplitude",aDly:"Amplitude delay",kick:"Startup kick",kDur:"Startup kick duration",kRmp:"Startup kick ramp",fTyp:"Filter type",iir:"IIR alpha",fir:"FIR profile"};const p=path.split(".");if(p[0]==="clT")return `${speedNames[Number(p[1])]} target RPM`;if(p[0]==="speeds"){if(p[2]==="ph")return `${speedNames[Number(p[1])]} phase ${Number(p[3])+1} offset`;return `${speedNames[Number(p[1])]} ${names[p[2]]||p[2]}`}return names[path]||path}
function renderPresetDiff(slot,title,d,report=null){const box=$(`presetPreview${slot}`);if(!box)return;box.classList.remove("hide");const diffText=d&&d.length?d.slice(0,36).map(x=>`${presetPathLabel(x.path)}: ${displayValue(x.path,x.from)} -> ${displayValue(x.path,x.to)}`).join("\n")+(d.length>36?`\n${d.length-36} more changes.`:""):"No differences from current motor settings.";if(report){renderReport(box,title,report,`<h4>Previewed changes</h4><pre>${esc(diffText)}</pre>`);return}box.textContent=`${title}\n${diffText}`}
function mergePresetShape(base,patch){const out=clone(base);function merge(a,b){Object.keys(b||{}).forEach(k=>{if(b[k]&&typeof b[k]==="object"&&!Array.isArray(b[k])){a[k]=a[k]||{};merge(a[k],b[k])}else a[k]=b[k]})}merge(out,patch);return out}
async function previewPreset(slot,sourceText=null,title="Preset load preview"){const box=$(`presetPreview${slot}`);let json=sourceText;if(!json){try{const res=await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({slot,action:"export"})});json=res.json}catch(e){if(box){box.classList.remove("hide");box.textContent=e.message}setLive(e.message);return null}}let parsed;try{parsed=JSON.parse(json)}catch(e){if(box){box.classList.remove("hide");box.innerHTML=`<h3>${esc(title)}</h3><div class="report-item report-error"><strong>Error:</strong> Preset JSON is not valid.</div>`}return null}const report=validatePresetImportObject(parsed),current=currentPresetShape(),target=sourceText?mergePresetShape(current,parsed):parsed,d=diffs(current,target);renderPresetDiff(slot,title,d,report);return{diff:d,report}}
async function loadPresets(){presetsData=await api("/api/presets");fillPresetCompare();const root=$("presetGrid");root.innerHTML="";presetsData.presets.forEach(p=>{const card=document.createElement("div");card.className="preset-card";card.innerHTML=`<h2>Slot ${p.slot+1}</h2><p>${p.stored?"Stored preset":"Empty slot"}</p><div class="field"><label for="presetName${p.slot}">Name</label><input id="presetName${p.slot}" type="text" value="${esc(p.name)}"></div><div class="button-row"><button data-pa="preview">Preview load</button><button data-pa="load">Load</button><button data-pa="save">Save current</button><button data-pa="rename">Rename</button><button data-pa="export">Export</button><button data-pa="previewImport">Preview import</button><button data-pa="import">Import</button><button class="danger" data-pa="clear">Clear</button></div><textarea id="presetText${p.slot}" rows="7" aria-label="Preset JSON"></textarea><div id="presetPreview${p.slot}" class="diff hide" aria-live="polite"></div>`;card.querySelectorAll("[data-pa]").forEach(b=>b.onclick=()=>presetAction(p.slot,b.dataset.pa));root.appendChild(card)});setLockedUI()}
async function presetAction(slot,action){let body={slot,action};if(action==="preview"){await previewPreset(slot);return}if(action==="previewImport"){await previewPreset(slot,$(`presetText${slot}`).value,"Import validation report");return}if(action==="load"){const r=await previewPreset(slot);if(!r||r.report.errors||!confirm("Load this preset into the live settings?"))return}if(action==="rename")body.name=$(`presetName${slot}`).value;if(action==="import"){const r=await previewPreset(slot,$(`presetText${slot}`).value,"Import validation report");if(!r||r.report.errors){setLive("Fix preset import errors before importing");return}if(!confirm(`Import this JSON into the preset slot?\n\n${r.report.warnings} warning${r.report.warnings===1?"":"s"} will be accepted.`))return;body.json=$(`presetText${slot}`).value}if(action==="clear"&&!confirm("Clear this preset?"))return;const res=await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body)});if(action==="export")$(`presetText${slot}`).value=res.json||"";await loadPresets();await loadSettings();setLive("Preset action complete")}
function fillPresetCompare(){["compareA","compareB"].forEach(id=>{const el=$(id);if(!el||el.children.length)return;for(let i=0;i<5;i++){const o=document.createElement("option");o.value=i;o.textContent=`Slot ${i+1}`;el.appendChild(o)}});if($("compareB"))$("compareB").value="1"}
async function comparePresetSlots(){const a=Number($("compareA").value),b=Number($("compareB").value),box=$("presetCompare");try{const ja=JSON.parse((await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({slot:a,action:"export"})})).json),jb=JSON.parse((await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({slot:b,action:"export"})})).json),d=diffs(ja,jb);box.classList.remove("hide");box.textContent=d.length?d.map(x=>`${presetPathLabel(x.path)}: ${displayValue(x.path,x.from)} -> ${displayValue(x.path,x.to)}`).join("\n"):"Preset slots match."}catch(e){box.classList.remove("hide");box.textContent=e.message}}
async function loadDiagnostics(){const d=await api("/api/diagnostics");diagnosticsData=d;const sys=d.system||{},cpu=sys.cpu||{},mem=sys.memory||{},flash=sys.flash||{},wave=sys.waveform||{},disp=d.display||{},body=$("diagnosticsBody");body.innerHTML=`<h2>Diagnostics</h2><div class="tool-grid"><div><h3>Build</h3><p>Firmware: ${esc(d.firmware)}</p><p>Build: ${esc(d.buildDate)}</p><p>Safe mode: ${d.safeMode?"yes":"no"}</p><p>Display: ${esc(disp.driver||"unknown")} via ${esc(disp.transport||"unknown")} / ${esc(disp.wiringProfile||"unknown")}, ${Number(disp.width||0)}x${Number(disp.height||0)}, ${disp.available?(disp.powered?"on":"sleeping"):disp.driver==="Headless"?"headless":"unavailable"}</p><p>Display capabilities: panel ${disp.physicalPanel?"yes":"no"}, power ${disp.powerControl?"yes":"no"}, brightness ${disp.brightnessControl?"yes":"no"}, colour ${disp.colourPanel?"yes":"no"}</p></div><div><h3>System</h3><p>CPU: core 0 ${Number(cpu.core0Percent||0).toFixed(0)}%, waveform ${Number(cpu.waveformPercent||0).toFixed(0)}%</p><p>Waveform: fill age ${Number(wave.bufferFillAgeMs||0)} ms, DMA ${wave.dmaRunning?"running":"idle"}</p><p>Heap: ${bytesText(mem.heapUsedBytes)} used, ${bytesText(mem.heapFreeBytes)} free</p><p>Sketch: ${bytesText(flash.sketchUsedBytes)} / ${bytesText(flash.sketchCapacityBytes)}</p><p>Filesystem: ${flash.filesystemMounted?`${bytesText(flash.filesystemUsedBytes)} / ${bytesText(flash.filesystemTotalBytes)}`:"not mounted"}</p></div><div><h3>Network</h3><p>${esc(d.network.status)} ${esc(d.network.ip||"")}</p><p>RSSI: ${d.network.rssi} dBm</p><p>Clients: ${d.network.clients}</p><p>Standby: ${esc(d.network.standbyModeText||optionLabel("standbyMode",d.network.standbyMode??0))}${d.network.ecoStandbySuspended?" (Wi-Fi suspended)":""}</p><p>Read-only mode: ${d.network.readOnlyMode?"on":"off"}</p><p>Device lock: ${d.network.deviceLockEnabled?"on":"off"}</p></div><div><h3>Amplifier</h3><p>${d.amp.enabled?`${Number(d.amp.temperatureC).toFixed(1)} C, thermal ${d.amp.thermalOk?"OK":"TRIPPED"}, warn ${Number(d.amp.warnC).toFixed(0)} C, shutdown ${Number(d.amp.shutdownC).toFixed(0)} C`:"not enabled"}</p></div></div><h3>Feature flags</h3><div class="log">${Object.keys(d.flags).map(k=>`${k}: ${d.flags[k]}`).join("\n")}</div><h3>Pins</h3><div class="log">${Object.keys(d.pins).map(k=>`${k}: GP${d.pins[k]}`).join("\n")}</div><h3>Files</h3><div class="log">settings: ${d.files.settings}\nknown-good: ${d.files.knownGood}\nboot marker: ${d.files.bootMarker}\nnetwork: ${d.files.network}\nerrors: ${d.files.errors}\npresets: ${d.files.presets.map(p=>`slot ${p.slot+1}=${p.stored}`).join(", ")}</div>`;renderEventFeed();renderBench()}
function relayStageOptions(){const count=Math.max(0,Number(statusData?.motor?.relayStageCount||0));let out="";for(let i=0;i<count;i++)out+=`<option value="${i}">Stage ${i}</option>`;return out}
function benchReportText(){
const m=statusData?.motor||{},n=statusData?.network||{},a=statusData?.amp||{},d=diagnosticsData,clObj=m.closedLoop||{},cl=closedLoopStatusText(clObj),met=clObj.metrics||{},tune=clObj.tuning||{},health=clObj.health||{},trend=clObj.trend||[],lastTrend=trend[trend.length-1]||{},lockPct=met.validSamples?Math.round((met.lockedSamples||0)*100/met.validSamples):0;
return[`TT Control bench report`,new Date().toISOString(),`State: ${m.state||"-"}`,`Speed: ${speedNames[m.speed]||m.speedName||"-"}`,`Frequency: ${m.frequency!==undefined?m.frequency.toFixed(2):"-"} Hz`,`Pitch: ${m.pitch!==undefined?m.pitch.toFixed(2):"-"}%`,`Closed loop: ${cl}`,`Closed-loop pitch target: ${optionLabel("closedLoopPitchTargetMode",clObj.pitchTargetMode)} reference ${Number(clObj.referenceTargetRpm||0).toFixed(3)} RPM, offset ${Number(clObj.pitchOffsetRpm||0).toFixed(3)} RPM`,`Closed-loop tuning: ${tune.stepName||"Idle"} - ${tune.recommendation||"-"}`,`Closed-loop stability: lock ${lockPct}%, avg abs ${Number(met.averageAbsErrorRpm||0).toFixed(3)} RPM, peak ${Number(met.peakAbsErrorRpm||0).toFixed(3)} RPM`,`Closed-loop events: ${Number(met.dropoutEvents||0)} dropouts, ${Number(met.saturationEvents||0)} saturation, ${Number(met.directionFaultEvents||0)} direction, ${Number(met.plausibilityEvents||0)} plausibility`,`Sensor health: accepted ${Number(health.acceptedTransitions||0)} of ${Number(health.totalTransitions||0)}, invalid ${Number(health.invalidTransitionPercent||0).toFixed(1)}%, debounced ${Number(health.debouncedTransitionPercent||0).toFixed(1)}%, jitter ${Number(health.averageJitterPercent||0).toFixed(2)}%`,`Trend: ${trend.length} samples${trend.length?`, latest error ${Number(lastTrend.errorRpm||0).toFixed(3)} RPM, correction ${Number(lastTrend.correctionHz||0).toFixed(3)} Hz`:""}`,`Relay test: ${m.relayTest?"on":"off"} stage ${m.relayStage??"-"}`,`Amp: ${a.enabled?(Number(a.temperatureC).toFixed(1)+" C, thermal "+(a.thermalOk?"OK":"TRIPPED")):"not enabled"}`,`Network: ${n.status||"-"} ${n.ip||""}`,d?`Firmware: ${d.firmware} ${d.buildDate}`:"Firmware: not loaded",d?`Pins: ${Object.keys(d.pins).map(k=>`${k}=GP${d.pins[k]}`).join(", ")}`:"Pins: not loaded"].join("\n")}
function renderBench(){
const root=$("benchBody");
if(!root||currentTab!=="bench")return;
if(root.contains(document.activeElement))return;
const m=statusData?.motor||{},a=statusData?.amp||{},ampText=a.enabled?`${Number(a.temperatureC).toFixed(1)} C, ${a.thermalOk?"OK":"TRIPPED"}`:"not enabled",cl=m.closedLoop||{},setup=cl.setup||{},clTile=closedLoopTileHtml(cl);
const metrics=cl.metrics||{},tune=cl.tuning||{},health=cl.health||{},trend=cl.trend||[],lastTrend=trend[trend.length-1]||{},lockPct=metrics.validSamples?Math.round((metrics.lockedSamples||0)*100/metrics.validSamples):0;
const clSetupCard=cl.compiled?`<div class="bench-card"><h3>Closed-loop setup</h3><p>Status: ${esc(cl.enabled?closedLoopStatusText(cl):"off")}</p><p>Pitch target: ${esc(optionLabel("closedLoopPitchTargetMode",cl.pitchTargetMode))}, reference ${Number(cl.referenceTargetRpm||0).toFixed(3)} RPM, offset ${Number(cl.pitchOffsetRpm||0).toFixed(3)} RPM</p><p>Setup: ${setup.active?`${Number(setup.countDelta||0)} counts, ${Number(setup.invalidDelta||0)} invalid, ${Number(setup.debouncedDelta||0)} debounced`:"idle"}</p><p>Suggested counts/rev: ${Number(setup.suggestedCountsPerRev||0)}</p><p>Pins: A ${setup.pinAHigh?"high":"low"}, B ${setup.pinBHigh?"high":"low"}</p><p>Tune: ${esc(tune.stepName||"Idle")} - ${esc(tune.recommendation||"-")}</p><p>Stability: lock ${lockPct}%, avg ${Number(metrics.averageAbsErrorRpm||0).toFixed(3)} RPM, peak ${Number(metrics.peakAbsErrorRpm||0).toFixed(3)} RPM, correction ${Number(metrics.averageCorrectionHz||0).toFixed(3)} Hz</p><p>Events: ${Number(metrics.dropoutEvents||0)} dropouts, ${Number(metrics.saturationEvents||0)} saturation</p><p>Sensor: ${Number(health.acceptedTransitions||0)} accepted, invalid ${Number(health.invalidTransitionPercent||0).toFixed(1)}%, debounced ${Number(health.debouncedTransitionPercent||0).toFixed(1)}%, jitter ${Number(health.averageJitterPercent||0).toFixed(2)}%</p><p>Trend: ${trend.length} samples${trend.length?`, error ${Number(lastTrend.errorRpm||0).toFixed(3)} RPM, correction ${Number(lastTrend.correctionHz||0).toFixed(3)} Hz`:""}</p><div class="button-row"><button data-bench="closedLoopReset">Reset controller</button><button data-bench="closedLoopSetupStart">Start setup</button><button data-bench="closedLoopSetupApply">Apply setup</button><button data-bench="closedLoopSetupStop">Stop setup</button><button data-bench="closedLoopTuneStart">Tune start</button><button data-bench="closedLoopTuneNext">Tune next</button><button data-bench="closedLoopTuneApply"${tune.canApplyRecommendation?"":" disabled"}>Tune apply</button><button data-bench="closedLoopTuneStop">Tune stop</button><button data-bench="closedLoopBasePreview">Preview base</button><button data-bench="closedLoopBaseApply">Apply base</button><button data-bench="closedLoopBaseSave">Save base</button></div></div>`:"";
root.innerHTML=`<div class="panel section-head"><h2>Bench test</h2><div class="dash-grid"><div class="dash-tile"><span>Motor state</span><strong>${esc(m.state||"-")}</strong></div><div class="dash-tile"><span>Relay test</span><strong>${m.relayTest?"On":"Off"}</strong></div><div class="dash-tile"><span>Amplifier</span><strong>${esc(ampText)}</strong></div>${clTile}</div></div><div class="bench-grid"><div class="bench-card"><h3>Pre-check</h3><div class="button-row"><button id="benchRefresh">Refresh diagnostics</button><button class="danger" data-bench="emergencyStop">Emergency stop</button><button data-bench="stop">Stop</button></div><p>Safe mode: ${diagnosticsData?.safeMode?"yes":"no"}</p><p>Network: ${esc(statusData?.network?.status||"-")} ${esc(statusData?.network?.ip||"")}</p></div><div class="bench-card"><h3>Relay outputs</h3><div class="field"><label for="benchRelayStage">Relay output</label><select id="benchRelayStage">${relayStageOptions()}</select></div><div class="button-row"><button data-bench="relayTest">Set output</button><button data-bench="relayOff">All off</button></div></div><div class="bench-card"><h3>Brake test</h3><div class="button-row"><button class="good" data-bench="start">Start motor</button><button class="danger" data-bench="stop">Brake stop</button><button class="danger" data-bench="emergencyStop">Emergency stop</button></div></div><div class="bench-card"><h3>Speed and pitch</h3><div class="button-row"><button data-bench-speed="0">33 RPM</button><button data-bench-speed="1">45 RPM</button><button data-bench-speed="2">78 RPM</button><button data-bench="resetPitch">Reset pitch</button></div><div class="field"><label for="benchPitch">Pitch percent</label><input id="benchPitch" type="number" min="-50" max="50" step="0.1" value="${m.pitch!==undefined?Number(m.pitch).toFixed(1):"0"}"></div><button id="benchSetPitch">Set pitch</button></div>${clSetupCard}<div class="bench-card"><h3>Report</h3><div class="button-row"><button id="benchMakeReport">Generate report</button></div><textarea id="benchReport" aria-label="Bench test report">${esc(benchReportText())}</textarea></div></div>`;
const relaySelect=$("benchRelayStage");
if(relaySelect){
if(Number(m.relayStageCount||0)>0)relaySelect.value=String(m.relayStage||0);
else{
relaySelect.closest(".bench-card")?.remove();
[...root.querySelectorAll(".dash-tile")].find(el=>el.querySelector("span")?.textContent==="Relay test")?.remove();
}
}
$("benchRefresh").onclick=()=>loadDiagnostics().catch(e=>setLive(e.message));
$("benchSetPitch").onclick=()=>control("setPitch",{pitch:Number($("benchPitch").value)}).catch(e=>setLive(e.message));
$("benchMakeReport").onclick=()=>{$("benchReport").value=benchReportText()};
document.querySelectorAll("[data-bench]").forEach(b=>b.onclick=()=>{const action=b.dataset.bench;if((action==="start"||action==="relayTest")&&!confirm("Run this bench test action now?"))return;const extra=action==="relayTest"?{stage:Number($("benchRelayStage").value)}:{};control(action,extra).catch(e=>setLive(e.message))});
document.querySelectorAll("[data-bench-speed]").forEach(b=>b.onclick=()=>setSpeedControl(b.dataset.benchSpeed).catch(e=>setLive(e.message)));
setLockedUI();
}
async function loadBench(){if(!diagnosticsData)await loadDiagnostics();else renderBench()}
async function exportBackup(){const backup={format:"TTControl backup",version:1,created:new Date().toISOString(),settings:await api("/api/settings"),network:await api("/api/network"),presets:[],errors:await api("/api/errors")};delete backup.network.config.password;delete backup.network.config.apPassword;delete backup.network.config.webPin;const p=await api("/api/presets");for(const slot of p.presets){if(slot.stored){try{const ex=await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({slot:slot.slot,action:"export"})});backup.presets.push({slot:slot.slot,name:slot.name,json:ex.json})}catch(e){}}}$("backupText").value=JSON.stringify(backup,null,2);addEvent("Backup exported")}
function validateBackupText(){let b;const box=$("backupReport");try{b=JSON.parse($("backupText").value)}catch(e){const r=newReport();reportIssue(r,"error","backup","Backup JSON is not valid.");renderReport(box,"Import validation report",r);return null}const report=validateBackupObject(b);renderReport(box,"Import validation report",report);return{backup:b,report}}
async function importBackup(){const checked=validateBackupText();if(!checked)return;const b=checked.backup,r=checked.report;if(r.errors){setLive("Fix backup import errors before importing");return}if(!confirm(`Import backup settings and presets?\n\n${r.warnings} warning${r.warnings===1?"":"s"} will be accepted. Network passwords are not included in backups.`))return;if(b.settings)await api("/api/settings",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(Object.assign({},b.settings,{save:true}))});if(b.network&&b.network.config){const n=Object.assign({},b.network.config);delete n.password;delete n.apPassword;delete n.webPin;await api("/api/network",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(n)})}if(Array.isArray(b.presets)){for(const p of b.presets){if(p.json)await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({slot:p.slot,action:"import",json:p.json})});if(p.name)await api("/api/preset",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({slot:p.slot,action:"rename",name:p.name})})}}await Promise.all([loadSettings(),loadNetwork(),loadPresets(),loadDiagnostics()]);addEvent("Backup imported");setLive("Backup imported")}
async function loadErrors(){const e=await api("/api/errors");$("errorLog").textContent=e.lines.join("\n")||"No errors"}
function setLarge(enabled){document.body.classList.toggle("large",enabled);try{localStorage.setItem("ttc_large",enabled?"1":"0")}catch(e){}}
function applyTheme(theme){if(!["system","light","dark","contrast"].includes(theme))theme="system";document.body.dataset.theme=theme;try{localStorage.setItem("ttc_theme",theme)}catch(e){}const el=$("themeSelect");if(el)el.value=theme}
function deviceHomeTab(){return homeTabs[deviceHomePage]||"dashboard"}
function applyDeviceHomePicker(){const home=$("homeSelect");if(!home)return;home.value=String(homeTabs[deviceHomePage]?deviceHomePage:0);home.disabled=false;setLockedUI()}
async function saveHomePreference(){const home=$("homeSelect");if(!home)return;const previous=deviceHomePage,value=Number(home.value);try{const pref=await api("/api/preferences",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify({homePage:value})});deviceHomePage=Number(pref.homePage)||0;if(networkData&&networkData.config){networkData.config.webHomePage=deviceHomePage;baselineNetwork=networkComparableFromConfig(networkData.config);updateNetworkDirty()}applyDeviceHomePicker();setLive(`Home page saved on device: ${tabNames[deviceHomeTab()]}`)}catch(e){deviceHomePage=previous;home.value=String(previous);setLive(e.message)}}
function initPrefs(){try{document.body.classList.toggle("large",localStorage.getItem("ttc_large")==="1");const legacy=localStorage.getItem("ttc_contrast")==="1"&&!localStorage.getItem("ttc_theme");applyTheme(legacy?"contrast":localStorage.getItem("ttc_theme")||"system")}catch(e){applyTheme("system")}const home=$("homeSelect");if(home){home.innerHTML=homeTabs.map((id,i)=>`<option value="${i}">${tabNames[id]}</option>`).join("");home.value="0";home.disabled=true;home.onchange=()=>saveHomePreference().catch(e=>setLive(e.message))}$("themeSelect").onchange=()=>applyTheme($("themeSelect").value);$("largeToggle").onclick=()=>setLarge(!document.body.classList.contains("large"))}
function loadTabContent(tab){if(tab==="network")loadNetwork().catch(e=>setLive(e.message));if(tab==="presets")loadPresets().catch(e=>setLive(e.message));if(tab==="bench")loadBench().catch(e=>setLive(e.message));if(tab==="diagnostics")loadDiagnostics().catch(e=>setLive(e.message));if(tab==="errors")loadErrors().catch(e=>setLive(e.message));if(tab==="calibrate")renderCalibrationTools();if(tab==="powerstage"){renderPowerStage();adaptOutputStatus()}}
function activateTab(tab,focus=false){if(!$(tab))tab="dashboard";currentTab=tab;const secondary=["calibrate","network","bench","diagnostics","errors"],tools=$("toolsNav");document.body.classList.toggle("dashboard-active",tab==="dashboard");document.querySelectorAll("[data-tab]").forEach(x=>x.setAttribute("aria-pressed",String(x.dataset.tab===tab)));if(tools){tools.open=secondary.includes(tab);tools.querySelector("summary").setAttribute("aria-label",secondary.includes(tab)?`Tools and system, current page ${tabNames[tab]}`:"Tools and system")}document.querySelectorAll("main section").forEach(s=>{const active=s.id===tab;s.classList.toggle("active",active);s.hidden=!active;s.tabIndex=-1});if(focus)$(tab).focus();loadTabContent(tab);if(tab==="dashboard")renderDashboard()}
function handleTabKey(e){const tabs=[...document.querySelectorAll("[data-tab]")],i=tabs.indexOf(e.currentTarget);let next=-1;if(e.key==="ArrowRight"||e.key==="ArrowDown")next=(i+1)%tabs.length;else if(e.key==="ArrowLeft"||e.key==="ArrowUp")next=(i+tabs.length-1)%tabs.length;else if(e.key==="Home")next=0;else if(e.key==="End")next=tabs.length-1;if(next<0)return;e.preventDefault();activateTab(tabs[next].dataset.tab,false);tabs[next].focus()}
function selectSpeedTab(next,focus=false){next=Number(next);if(next===2&&!is78Enabled()){const msg=disabled78Message();alert(msg);setLive(msg);return}captureSpeedTab();speedTab=next;renderSpeedSettings();const btn=document.querySelector(`[data-speed-tab="${speedTab}"]`);if(focus&&btn)btn.focus()}
function handleSpeedTabKey(e){const tabs=[...document.querySelectorAll("[data-speed-tab]")].filter(b=>!b.hidden),i=tabs.indexOf(e.currentTarget);let next=-1;if(e.key==="ArrowRight"||e.key==="ArrowDown")next=(i+1)%tabs.length;else if(e.key==="ArrowLeft"||e.key==="ArrowUp")next=(i+tabs.length-1)%tabs.length;else if(e.key==="Home")next=0;else if(e.key==="End")next=tabs.length-1;if(next<0)return;e.preventDefault();selectSpeedTab(tabs[next].dataset.speedTab,true)}
function wire(){initPrefs();try{authToken=sessionStorage.getItem("ttc_token")||""}catch(e){}document.querySelectorAll("[data-tab]").forEach(b=>{b.onclick=()=>activateTab(b.dataset.tab);b.onkeydown=handleTabKey});document.querySelectorAll("[data-mode]").forEach(b=>b.onclick=()=>{dashboardMode=b.dataset.mode;document.querySelectorAll("[data-mode]").forEach(x=>x.setAttribute("aria-pressed",String(x===b)));renderDashboard()});document.querySelectorAll("[data-action]").forEach(b=>b.onclick=()=>control(b.dataset.action).catch(e=>setLive(e.message)));document.querySelectorAll("[data-speed]").forEach(b=>b.onclick=()=>setSpeedControl(b.dataset.speed).catch(e=>setLive(e.message)));document.querySelectorAll("[data-speed-tab]").forEach(b=>{b.onclick=()=>selectSpeedTab(b.dataset.speedTab);b.onkeydown=handleSpeedTabKey});$("unlockWeb").onclick=()=>unlockWeb().catch(e=>setLive(e.message));$("lockWeb").onclick=()=>lockWeb().catch(e=>setLive(e.message));$("setSimplePitch").onclick=()=>control("setPitch",{pitch:Number($("simplePitch").value)}).catch(e=>setLive(e.message));$("settingsSearch").oninput=filterSettings;$("reviewSettings").onclick=reviewSettingsChanges;$("applySave").onclick=()=>applySettings(true).catch(e=>setLive(e.message));$("applyOnly").onclick=()=>applySettings(false).catch(e=>setLive(e.message));$("discardSettings").onclick=loadSettings;$("factoryReset").onclick=()=>{if(confirm("Factory reset all settings and presets?"))control("factoryReset").then(()=>Promise.all([loadSettings(),loadNetwork()])).catch(e=>setLive(e.message))};$("resetRuntime").onclick=()=>control("resetRuntime").catch(e=>setLive(e.message));$("saveNetwork").onclick=()=>saveNetwork().catch(e=>setLive(e.message));$("discardNetwork").onclick=loadNetwork;$("scanNetworks").onclick=()=>scanNetworks(true).catch(e=>setLive(e.message));$("comparePresets").onclick=()=>comparePresetSlots().catch(e=>setLive(e.message));$("exportBackup").onclick=()=>exportBackup().catch(e=>setLive(e.message));$("validateBackup").onclick=()=>validateBackupText();$("importBackup").onclick=()=>importBackup().catch(e=>setLive(e.message));$("clearErrors").onclick=()=>api("/api/errors",{method:"POST"}).then(()=>{addEvent("Error log cleared");loadErrors()}).catch(e=>setLive(e.message))}
async function start(){document.body.setAttribute("aria-busy","true");wire();try{await loadSchema();const results=await Promise.allSettled([loadAuth(),loadStatus(),loadSettings(),loadNetwork()]),failed=results.filter(r=>r.status==="rejected");if(failed.length)setLive(`${failed.length} section${failed.length===1?"":"s"} could not be loaded`);else setLive("Web UI ready");activateTab(deviceHomeTab(),false);startStatusStream();setInterval(()=>loadAuth().catch(()=>{}),10000)}finally{document.body.setAttribute("aria-busy","false")}}
start().catch(e=>setLive(e.message));
</script>
</body>
</html>
)HTML";

static const char SETUP_HTML[] = R"HTML(
<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>TT Control Wi-Fi Setup</title>
<style>
:root{color-scheme:light dark;--bg:#ecefeb;--panel:#fff;--text:#17201c;--muted:#59645e;--line:#c6cec9;--accent:#1b665e;--accent-fill:#185e57;--accent-text:#fff;--danger:#a52b24;--danger-text:#fff;--focus:#d47c00}
@media (prefers-color-scheme:dark){:root{--bg:#111613;--panel:#1a211d;--text:#f2f5f1;--muted:#b8c2bc;--line:#465249;--accent:#83d8cb;--accent-fill:#17635b;--accent-text:#fff;--danger:#a83d35;--danger-text:#fff;--focus:#ffd166}}
*{box-sizing:border-box}[hidden]{display:none!important}body{margin:0;background:var(--bg);color:var(--text);font:18px/1.5 system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif}.wrap{max-width:820px;margin:0 auto;padding:1rem}header,.panel{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:1rem;margin:1rem 0}h1{font-size:1.6rem;margin:.2rem 0}.muted{color:var(--muted)}label{display:block;font-weight:700;margin:.8rem 0 .25rem}input,select,button{font:inherit;border:1px solid var(--line);border-radius:6px;background:var(--panel);color:var(--text)}input,select{width:100%;min-height:50px;padding:.45rem .6rem}button{min-height:50px;padding:.55rem .9rem;margin:.25rem .25rem .25rem 0;cursor:pointer;font-weight:700}button:hover:not(:disabled){border-color:var(--accent)}button.primary{background:var(--accent-fill);border-color:var(--accent-fill);color:var(--accent-text)}button.danger{background:var(--danger);border-color:var(--danger);color:var(--danger-text)}button:focus-visible,input:focus-visible,select:focus-visible{outline:4px solid var(--focus);outline-offset:2px}.check{display:flex;align-items:center;gap:.6rem}.check input{width:1.2rem}.networks button{display:block;width:100%;text-align:left}.notice{border-left:4px solid var(--accent)}.steps{display:grid;grid-template-columns:repeat(3,1fr);gap:.4rem}.steps button[aria-current=true]{border-color:var(--accent);background:var(--bg)}.field-error{color:var(--danger);font-weight:700;min-height:1.2em}.row{display:grid;grid-template-columns:1fr 1fr;gap:.75rem}.button-row{display:flex;flex-wrap:wrap;gap:.5rem}.summary{white-space:pre-wrap;background:var(--bg);border:1px solid var(--line);border-radius:6px;padding:.75rem}@media(prefers-reduced-motion:reduce){*{scroll-behavior:auto!important;transition:none!important;animation:none!important}}@media(max-width:700px){.steps,.row{grid-template-columns:1fr}}
</style>
</head>
<body>
<div class="wrap">
<header>
<h1>TT Control Wi-Fi Setup</h1>
<p class="muted">This open setup network only allows network configuration. Motor controls and device settings are blocked until the device is reached through your configured Wi-Fi network.</p>
</header>
<section class="panel notice" id="status" aria-live="polite">Loading network status</section>
<nav class="steps" aria-label="Setup steps"><button data-step="0" aria-current="true">1. Network</button><button data-step="1" aria-current="false">2. Address</button><button data-step="2" aria-current="false">3. Setup AP</button></nav>
<section class="panel" id="step0" tabindex="-1">
<h2>Network</h2>
<label class="check"><input id="enabled" type="checkbox" checked> Wi-Fi enabled</label>
<label for="mode">Connection mode</label><select id="mode"><option value="0">Setup AP only</option><option value="1">Connect to Wi-Fi</option><option value="2">Connect to Wi-Fi and keep setup AP</option></select>
<label for="hostname">Hostname</label><input id="hostname" type="text">
<label for="ssid">Wi-Fi network name</label><input id="ssid" type="text" autocomplete="off"><div id="ssidErr" class="field-error" aria-live="polite"></div>
<label class="check"><input id="hiddenSsid" type="checkbox"> Hidden network</label>
<label for="password">Wi-Fi password</label><input id="password" type="password" autocomplete="new-password">
<label class="check"><input id="clearPassword" type="checkbox"> Remove the saved Wi-Fi password</label>
<button id="scan">Scan Wi-Fi networks</button>
</section>
<section class="panel" id="step1" tabindex="-1" hidden>
<h2>Address</h2>
<label class="check"><input id="dhcp" type="checkbox" checked> Use DHCP</label>
<div class="row"><div><label for="staticIp">Static IP</label><input id="staticIp" type="text" inputmode="numeric"><div id="staticIpErr" class="field-error" aria-live="polite"></div></div><div><label for="gateway">Gateway</label><input id="gateway" type="text" inputmode="numeric"><div id="gatewayErr" class="field-error" aria-live="polite"></div></div></div>
<div class="row"><div><label for="subnet">Subnet mask</label><input id="subnet" type="text" inputmode="numeric"><div id="subnetErr" class="field-error" aria-live="polite"></div></div><div><label for="dns">DNS server</label><input id="dns" type="text" inputmode="numeric"><div id="dnsErr" class="field-error" aria-live="polite"></div></div></div>
</section>
<section class="panel" id="step2" tabindex="-1" hidden>
<h2>Setup AP</h2>
<label class="check"><input id="apFallback" type="checkbox" checked> Reopen setup network if Wi-Fi connection fails</label>
<label for="apSsid">Setup network name</label><input id="apSsid" type="text"><div id="apSsidErr" class="field-error" aria-live="polite"></div>
<label for="apPassword">Setup network password</label><input id="apPassword" type="password" autocomplete="new-password" aria-describedby="apHelp"><p id="apHelp" class="muted">Blank keeps the saved password. Open setup mode only allows Wi-Fi configuration.</p><div id="apPasswordErr" class="field-error" aria-live="polite"></div>
<label class="check"><input id="clearApPassword" type="checkbox"> Remove the saved setup password and make the setup network open</label>
<label for="apChannel">Setup channel</label><input id="apChannel" type="number" min="1" max="13" step="1"><div id="apChannelErr" class="field-error" aria-live="polite"></div>
<h3>Summary</h3><div id="summary" class="summary"></div>
</section>
<div class="panel button-row"><button id="back">Back</button><button id="next" class="primary">Next</button><button class="primary" id="save" hidden>Save and reconnect</button></div>
<section class="panel networks" id="networks"></section>
</div>
<script>
const $=id=>document.getElementById(id);
function esc(v){return String(v??"").replace(/[&<>"']/g,c=>({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;","'":"&#39;"}[c]))}
async function api(path,opts){const r=await fetch(path,opts);const t=await r.text();let d={};try{d=t?JSON.parse(t):{}}catch(e){throw new Error(t||r.statusText)}if(!r.ok)throw new Error(d.error||r.statusText);return d}
let step=0;
function setStatus(n){$("status").innerHTML=`<strong>${esc(n.status)}</strong><br>Address: ${esc(n.ip||"none")}<br>SSID: ${esc(n.ssid||"none")}`}
function err(id,msg){$(id).textContent=msg||"";return !msg}
function validIp(v){return /^(\d{1,3}\.){3}\d{1,3}$/.test(v)&&v.split(".").every(x=>Number(x)>=0&&Number(x)<=255)}
function updateSummary(){if(!$("summary"))return;const apSecurity=$("clearApPassword").checked?"open":$("apPassword").value?"new password":"keep saved setting";$("summary").textContent=`Mode: ${$("mode").selectedOptions[0]?.textContent||""}\nHostname: ${$("hostname").value||"ttcontrol"}\nWi-Fi: ${$("ssid").value||"not set"}${$("hiddenSsid").checked?" (hidden)":""}\nAddress: ${$("dhcp").checked?"DHCP":$("staticIp").value}\nSetup AP: ${$("apSsid").value||"TTControl-Setup"}\nSetup AP security: ${apSecurity}`}
function showStep(n){step=Math.max(0,Math.min(2,n));[0,1,2].forEach(i=>{$(`step${i}`).hidden=i!==step;document.querySelector(`[data-step="${i}"]`).setAttribute("aria-current",String(i===step))});$("back").disabled=step===0;$("next").hidden=step===2;$("save").hidden=step!==2;updateSummary();$(`step${step}`).focus()}
function validate(n=step){let ok=true;err("ssidErr","");err("apSsidErr","");err("apPasswordErr","");err("apChannelErr","");["staticIp","gateway","subnet","dns"].forEach(k=>err(`${k}Err`,""));if(n===0&&Number($("mode").value)!==0&&!$("ssid").value.trim())ok=err("ssidErr","Wi-Fi network name is required for station mode.")&&ok;if(n===1&&!$("dhcp").checked){["staticIp","gateway","subnet","dns"].forEach(k=>{if(!validIp($(k).value.trim()))ok=err(`${k}Err`,"Enter a valid IPv4 address.")&&ok})}if(n===2){if(!$("apSsid").value.trim())ok=err("apSsidErr","Setup network name is required.")&&ok;if($("apPassword").value&&$("apPassword").value.length<8)ok=err("apPasswordErr","Use at least 8 characters, leave blank to keep the saved password, or select remove.")&&ok;const ch=Number($("apChannel").value);if(ch<1||ch>13)ok=err("apChannelErr","Choose channel 1 through 13.")&&ok}return ok}
async function load(){const n=await api("/api/network");setStatus(n);const c=n.config;$("enabled").checked=c.enabled;$("mode").value=c.mode;$("hostname").value=c.hostname;$("ssid").value=c.ssid;$("hiddenSsid").checked=!!c.hiddenSsid;$("password").value="";$("clearPassword").checked=false;$("clearPassword").disabled=!c.passwordSet;$("dhcp").checked=c.dhcp;$("staticIp").value=c.staticIp;$("gateway").value=c.gateway;$("subnet").value=c.subnet;$("dns").value=c.dns;$("apFallback").checked=c.apFallback;$("apSsid").value=c.apSsid;$("apPassword").value="";$("clearApPassword").checked=false;$("clearApPassword").disabled=!c.apPasswordSet;$("apChannel").value=c.apChannel;updateSummary()}
function body(){const out={enabled:$("enabled").checked,mode:Number($("mode").value),hostname:$("hostname").value,ssid:$("ssid").value,hiddenSsid:$("hiddenSsid").checked,dhcp:$("dhcp").checked,staticIp:$("staticIp").value,gateway:$("gateway").value,subnet:$("subnet").value,dns:$("dns").value,apFallback:$("apFallback").checked,apSsid:$("apSsid").value,apChannel:Number($("apChannel").value)};if($("password").value!=="")out.password=$("password").value;if($("apPassword").value!=="")out.apPassword=$("apPassword").value;if($("clearPassword").checked)out.clearPassword=true;if($("clearApPassword").checked)out.clearApPassword=true;return out}
async function save(){if(![0,1,2].every(i=>validate(i)))return;const n=await api("/api/network",{method:"POST",headers:{"Content-Type":"application/json"},body:JSON.stringify(body())});setStatus(n);$("status").innerHTML+="<br>Saved. If the setup network closes, reconnect through the configured Wi-Fi network."}
async function scan(start=true){$("networks").textContent="Scanning";const d=await api(`/api/network/scan${start?"?start=1":""}`);if(d.scanning){setTimeout(()=>scan(false).catch(e=>$("networks").textContent=e.message),1200);return}$("networks").innerHTML=`<h2>Networks</h2>${d.networks.map(n=>`<button data-ssid="${esc(n.ssid)}">${esc(n.ssid||"(hidden)")} (${n.rssi} dBm)</button>`).join("")||"No networks found"}`;document.querySelectorAll("[data-ssid]").forEach(b=>b.onclick=()=>{if(!b.dataset.ssid)return;$("ssid").value=b.dataset.ssid;$("hiddenSsid").checked=false;updateSummary()})}
document.querySelectorAll("input,select").forEach(el=>{el.oninput=updateSummary;el.onchange=updateSummary});$("password").oninput=()=>{if($("password").value)$("clearPassword").checked=false;updateSummary()};$("apPassword").oninput=()=>{if($("apPassword").value)$("clearApPassword").checked=false;updateSummary()};$("clearPassword").onchange=()=>{if($("clearPassword").checked)$("password").value="";updateSummary()};$("clearApPassword").onchange=()=>{if($("clearApPassword").checked)$("apPassword").value="";updateSummary()};document.querySelectorAll("[data-step]").forEach(b=>b.onclick=()=>{if(validate(step))showStep(Number(b.dataset.step))});$("back").onclick=()=>showStep(step-1);$("next").onclick=()=>{if(validate(step))showStep(step+1)};$("save").onclick=()=>save().catch(e=>$("status").textContent=e.message);$("scan").onclick=()=>scan(true).catch(e=>$("networks").textContent=e.message);load().then(()=>showStep(0)).catch(e=>$("status").textContent=e.message);
</script>
</body>
</html>
)HTML";

// Counts bytes that would be written to a streaming JSON response. This lets the schema endpoint set Content-Length without allocating the whole schema string.
class CountingPrint : public Print {
public:
    size_t length = 0;

    size_t write(uint8_t) override {
        length++;
        return 1;
    }

    size_t write(const uint8_t*, size_t size) override {
        length += size;
        return size;
    }
};

// Buffers small chunks before sending them to WebServer, reducing per-byte send overhead while still avoiding one large response allocation.
class ServerBufferedPrint : public Print {
public:
    explicit ServerBufferedPrint(HTTPServer& server)
        : _server(server),
          _used(0) {
    }

    ~ServerBufferedPrint() {
        flush();
    }

    size_t write(uint8_t value) override {
        if (_used >= sizeof(_buffer)) flush();
        _buffer[_used++] = (char)value;
        return 1;
    }

    size_t write(const uint8_t* data, size_t size) override {
        size_t written = 0;
        while (written < size) {
            if (_used >= sizeof(_buffer)) flush();
            size_t room = sizeof(_buffer) - _used;
            size_t count = size - written;
            if (count > room) count = room;
            memcpy(_buffer + _used, data + written, count);
            _used += count;
            written += count;
        }
        return size;
    }

    void flush() override {
        if (_used == 0) return;
        _server.sendContent(_buffer, _used);
        _used = 0;
    }

private:
    HTTPServer& _server;
    char _buffer[WEB_RESPONSE_CHUNK_BYTES];
    size_t _used;
};

class JsonBodyReader {
public:
    JsonBodyReader(const char* data, size_t size) : _next(data), _remaining(size) {}

    int read() {
        if (_remaining == 0) return -1;
        _remaining--;
        return (uint8_t)*_next++;
    }

    size_t readBytes(char* buffer, size_t size) {
        if (size > _remaining) size = _remaining;
        memcpy(buffer, _next, size);
        _next += size;
        _remaining -= size;
        return size;
    }

    bool onlyWhitespaceRemains() const {
        for (size_t i = 0; i < _remaining; i++) {
            char ch = _next[i];
            if (ch != ' ' && ch != '\t' && ch != '\n' && ch != '\r') return false;
        }
        return true;
    }

private:
    const char* _next;
    size_t _remaining;
};

// Intercept the raw-body start notification so our reader can enforce the
// size and time limits before Arduino-Pico reads the body.
class RawJsonRequestHandler : public RequestHandler {
public:
    RawJsonRequestHandler(const char* uri,
                          HTTPServer::THandlerFunction handler,
                          HTTPServer::THandlerFunction rawHandler)
        : _uri(uri),
          _handler(handler),
          _rawHandler(rawHandler) {
    }

    bool canHandle(HTTPServer&, HTTPMethod method, String uri) override {
        return method == HTTP_POST && strcmp(uri.c_str(), _uri) == 0;
    }

    bool canRaw(HTTPServer& server, String uri) override {
        return canHandle(server, HTTP_POST, uri);
    }

    bool canUpload(HTTPServer&, String) override {
        return false;
    }

    bool handle(HTTPServer&, HTTPMethod, String) override {
        _handler();
        return true;
    }

    void raw(HTTPServer&, String, HTTPRaw& raw) override {
        if (raw.status == RAW_START) _rawHandler();
    }

private:
    const char* _uri;
    HTTPServer::THandlerFunction _handler;
    HTTPServer::THandlerFunction _rawHandler;
};

static void writeComma(Print& out, bool& first) {
    if (first) {
        first = false;
    } else {
        out.write(',');
    }
}

static void writeJsonString(Print& out, const char* text) {
    // Minimal JSON string writer for streamed responses. ArduinoJson is still used where object construction is simpler and memory cost is acceptable.
    out.write('"');
    if (text) {
        while (*text) {
            char c = *text++;
            switch (c) {
                case '"': out.print("\\\""); break;
                case '\\': out.print("\\\\"); break;
                case '\b': out.print("\\b"); break;
                case '\f': out.print("\\f"); break;
                case '\n': out.print("\\n"); break;
                case '\r': out.print("\\r"); break;
                case '\t': out.print("\\t"); break;
                default:
                    if ((uint8_t)c < 0x20) {
                        char escaped[7];
                        snprintf(escaped, sizeof(escaped), "\\u%04x", (unsigned int)(uint8_t)c);
                        out.print(escaped);
                    } else {
                        out.write((uint8_t)c);
                    }
                    break;
            }
        }
    }
    out.write('"');
}

static void writeKey(Print& out, const char* key) {
    writeJsonString(out, key);
    out.write(':');
}

static void writeStringProp(Print& out, bool& first, const char* key, const char* value) {
    writeComma(out, first);
    writeKey(out, key);
    writeJsonString(out, value);
}

static void writeBoolProp(Print& out, bool& first, const char* key, bool value) {
    writeComma(out, first);
    writeKey(out, key);
    out.print(value ? "true" : "false");
}

static void writeIntProp(Print& out, bool& first, const char* key, long value) {
    writeComma(out, first);
    writeKey(out, key);
    out.print(value);
}

static void writeUIntProp(Print& out, bool& first, const char* key, unsigned long value) {
    writeComma(out, first);
    writeKey(out, key);
    out.print(value);
}

static void writeFloatValue(Print& out, float value) {
    // JSON has no NaN/Inf representation. Emit null instead of invalid JSON.
    if (!isfinite(value)) {
        out.print("null");
        return;
    }
    out.print(value, 4);
}

static void writeFloatProp(Print& out, bool& first, const char* key, float value) {
    writeComma(out, first);
    writeKey(out, key);
    writeFloatValue(out, value);
}

static void beginObjectProp(Print& out, bool& first, const char* key) {
    writeComma(out, first);
    writeKey(out, key);
    out.write('{');
}

static void beginArrayProp(Print& out, bool& first, const char* key) {
    writeComma(out, first);
    writeKey(out, key);
    out.write('[');
}

static void formatIpBytes(const uint8_t bytes[4], char* buffer, size_t bufferSize) {
    snprintf(buffer, bufferSize, "%u.%u.%u.%u",
             (unsigned)bytes[0], (unsigned)bytes[1], (unsigned)bytes[2], (unsigned)bytes[3]);
}

static void formatIpAddress(const IPAddress& ip, char* buffer, size_t bufferSize) {
    snprintf(buffer, bufferSize, "%u.%u.%u.%u",
             (unsigned)ip[0], (unsigned)ip[1], (unsigned)ip[2], (unsigned)ip[3]);
}

static void formatMacAddress(char* buffer, size_t bufferSize) {
    uint8_t mac[6] = {0};
    WiFi.macAddress(mac);
    snprintf(buffer, bufferSize, "%02x:%02x:%02x:%02x:%02x:%02x",
             (unsigned)mac[0], (unsigned)mac[1], (unsigned)mac[2],
             (unsigned)mac[3], (unsigned)mac[4], (unsigned)mac[5]);
}

static const char* networkModeName(uint8_t mode) {
    if (mode == NETWORK_MODE_STA) return "Station";
    if (mode == NETWORK_MODE_STA_AP) return "Station + setup AP";
    return "Setup AP";
}

static const char* networkStandbyModeName(uint8_t mode) {
    return mode == NETWORK_STANDBY_ECO ? "Eco standby" : "Network standby";
}

static const char* speedName(SpeedMode speed) {
    if (speed == SPEED_33) return "33 RPM";
    if (speed == SPEED_45) return "45 RPM";
    return "78 RPM";
}

static const char* motorStateName() {
    if (motor.isRelayTestMode()) return "RELAY TEST";
    switch (motor.getState()) {
        case STATE_STANDBY: return "STANDBY";
        case STATE_STOPPED: return "STOPPED";
        case STATE_STARTING: return "STARTING";
        case STATE_RUNNING: return motor.isSpeedRamping() ? "RAMPING" : "RUNNING";
        case STATE_STOPPING: return "BRAKING";
    }
    return "UNKNOWN";
}

static void populateSystemMetrics(JsonObject target) {
    // Object-builder version used by fallback JSON paths.
    SystemMetricsSnapshot metrics = systemMonitor.snapshot();

    JsonObject cpu = target["cpu"].to<JsonObject>();
    cpu["core0Percent"] = metrics.core0LoadPercent;
    cpu["waveformPercent"] = metrics.core1LoadPercent;

    JsonObject memory = target["memory"].to<JsonObject>();
    memory["heapTotalBytes"] = metrics.heapTotalBytes;
    memory["heapUsedBytes"] = metrics.heapUsedBytes;
    memory["heapFreeBytes"] = metrics.heapFreeBytes;
    memory["psramTotalBytes"] = metrics.psramTotalBytes;
    memory["psramUsedBytes"] = metrics.psramUsedBytes;
    memory["psramFreeBytes"] = metrics.psramFreeBytes;

    JsonObject flash = target["flash"].to<JsonObject>();
    flash["totalBytes"] = metrics.flashTotalBytes;
    flash["sketchUsedBytes"] = metrics.sketchUsedBytes;
    flash["sketchCapacityBytes"] = metrics.sketchCapacityBytes;
    flash["filesystemUsedBytes"] = metrics.filesystemUsedBytes;
    flash["filesystemTotalBytes"] = metrics.filesystemTotalBytes;
    flash["filesystemCapacityBytes"] = metrics.filesystemCapacityBytes;
    flash["filesystemMounted"] = metrics.filesystemMounted;

    JsonObject waveformJson = target["waveform"].to<JsonObject>();
    uint32_t now = millis();
    uint32_t lastFillMs = waveform.getLastBufferFillMs();
    waveformJson["lastBufferFillMs"] = lastFillMs;
    waveformJson["bufferFillAgeMs"] = lastFillMs == 0 ? 0 : now - lastFillMs;
    waveformJson["bufferFillCount"] = waveform.getBufferFillCount();
    waveformJson["dmaRunning"] = waveform.isDmaRunning();
}

static void streamSystemMetrics(Print& out, bool& first) {
    // Streaming version used by high-frequency status endpoints.
    SystemMetricsSnapshot metrics = systemMonitor.snapshot();

    beginObjectProp(out, first, "system");
    bool objectFirst = true;

    beginObjectProp(out, objectFirst, "cpu");
    bool nestedFirst = true;
    writeFloatProp(out, nestedFirst, "core0Percent", metrics.core0LoadPercent);
    writeFloatProp(out, nestedFirst, "waveformPercent", metrics.core1LoadPercent);
    out.write('}');

    beginObjectProp(out, objectFirst, "memory");
    nestedFirst = true;
    writeUIntProp(out, nestedFirst, "heapTotalBytes", metrics.heapTotalBytes);
    writeUIntProp(out, nestedFirst, "heapUsedBytes", metrics.heapUsedBytes);
    writeUIntProp(out, nestedFirst, "heapFreeBytes", metrics.heapFreeBytes);
    writeUIntProp(out, nestedFirst, "psramTotalBytes", metrics.psramTotalBytes);
    writeUIntProp(out, nestedFirst, "psramUsedBytes", metrics.psramUsedBytes);
    writeUIntProp(out, nestedFirst, "psramFreeBytes", metrics.psramFreeBytes);
    out.write('}');

    beginObjectProp(out, objectFirst, "flash");
    nestedFirst = true;
    writeUIntProp(out, nestedFirst, "totalBytes", metrics.flashTotalBytes);
    writeUIntProp(out, nestedFirst, "sketchUsedBytes", metrics.sketchUsedBytes);
    writeUIntProp(out, nestedFirst, "sketchCapacityBytes", metrics.sketchCapacityBytes);
    writeUIntProp(out, nestedFirst, "filesystemUsedBytes", metrics.filesystemUsedBytes);
    writeUIntProp(out, nestedFirst, "filesystemTotalBytes", metrics.filesystemTotalBytes);
    writeUIntProp(out, nestedFirst, "filesystemCapacityBytes", metrics.filesystemCapacityBytes);
    writeBoolProp(out, nestedFirst, "filesystemMounted", metrics.filesystemMounted);
    out.write('}');

    beginObjectProp(out, objectFirst, "waveform");
    nestedFirst = true;
    uint32_t now = millis();
    uint32_t lastFillMs = waveform.getLastBufferFillMs();
    writeUIntProp(out, nestedFirst, "lastBufferFillMs", lastFillMs);
    writeUIntProp(out, nestedFirst, "bufferFillAgeMs", lastFillMs == 0 ? 0 : now - lastFillMs);
    writeUIntProp(out, nestedFirst, "bufferFillCount", waveform.getBufferFillCount());
    writeFloatProp(out, nestedFirst, "sampleRateHz", waveform.getSampleRateHz());
    writeUIntProp(out, nestedFirst, "dmaIrqCount", waveform.getDmaIrqCount());
    writeUIntProp(out, nestedFirst, "dmaRearmCount", waveform.getDmaRearmCount());
    writeUIntProp(out, nestedFirst, "dmaDesyncCount", waveform.getDmaDesyncCount());
    writeBoolProp(out, nestedFirst, "dmaRunning", waveform.isDmaRunning());
    out.write('}');

    out.write('}');
}

static float clampFloatValue(float value, float minValue, float maxValue) {
    if (!isfinite(value)) return minValue;
    if (value < minValue) return minValue;
    if (value > maxValue) return maxValue;
    return value;
}

static int clampIntValue(int value, int minValue, int maxValue) {
    if (value < minValue) return minValue;
    if (value > maxValue) return maxValue;
    return value;
}

static bool jsonMutationValid = true;
static char jsonMutationError[96] = "";

static void beginJsonMutation() {
    jsonMutationValid = true;
    jsonMutationError[0] = 0;
}

static void rejectJsonValue(const char* key, const char* expected) {
    if (!jsonMutationValid) return;
    jsonMutationValid = false;
    snprintf(jsonMutationError, sizeof(jsonMutationError), "%s must be %s", key, expected);
}

static const char* jsonText(JsonVariantConst value) {
    JsonString text = value.as<JsonString>();
    if (text.isNull() || strlen(text.c_str()) != text.size()) return nullptr;
    return text.c_str();
}

static void copyJsonString(JsonObject obj, const char* key, char* target,
                           size_t targetSize, size_t minLength = 0, bool allowEmpty = false) {
    JsonVariant value = obj[key];
    if (value.isNull()) return;

    const char* text = jsonText(value);
    if (!text) {
        rejectJsonValue(key, "a string without NUL characters");
        return;
    }
    size_t length = strlen(text);
    if (length == 0 && !allowEmpty) return;
    if (length < minLength || length >= targetSize) {
        char expected[48];
        snprintf(expected, sizeof(expected), "between %u and %u bytes", (unsigned)minLength, (unsigned)targetSize - 1);
        rejectJsonValue(key, expected);
        return;
    }
    memcpy(target, text, length + 1);
}

static void setBool(JsonObject obj, const char* key, bool& target) {
    JsonVariant value = obj[key];
    if (value.isNull()) return;
    if (!value.is<bool>()) {
        rejectJsonValue(key, "a boolean");
        return;
    }
    target = value.as<bool>();
}

static void setByte(JsonObject obj, const char* key, uint8_t& target, int minValue, int maxValue) {
    JsonVariant value = obj[key];
    if (value.isNull()) return;
    if (!value.is<int>()) {
        rejectJsonValue(key, "an integer");
        return;
    }
    target = (uint8_t)clampIntValue(value.as<int>(), minValue, maxValue);
}

#if CLOSED_LOOP_SPEED_ENABLE
static void setUInt16(JsonObject obj, const char* key, uint16_t& target, int minValue, int maxValue) {
    JsonVariant value = obj[key];
    if (value.isNull()) return;
    if (!value.is<int>()) {
        rejectJsonValue(key, "an integer");
        return;
    }
    target = (uint16_t)clampIntValue(value.as<int>(), minValue, maxValue);
}
#endif

static void setFloat(JsonObject obj, const char* key, float& target, float minValue, float maxValue) {
    JsonVariant value = obj[key];
    if (value.isNull()) return;
    if (!value.is<float>()) {
        rejectJsonValue(key, "a number");
        return;
    }
    target = clampFloatValue(value.as<float>(), minValue, maxValue);
}

static bool parseIpString(const char* text, uint8_t out[4]) {
    if (!text) return false;
    for (uint8_t i = 0; i < 4; i++) {
        unsigned value = 0;
        unsigned digits = 0;
        while (*text >= '0' && *text <= '9' && digits < 3) {
            value = value * 10 + (*text++ - '0');
            digits++;
        }
        if (digits == 0 || value > 255 || *text != (i < 3 ? '.' : '\0')) return false;
        out[i] = (uint8_t)value;
        text++;
    }
    return true;
}

static void streamOptionPair(Print& out, bool& first, int value, const char* label) {
    writeComma(out, first);
    out.write('[');
    out.print(value);
    out.write(',');
    writeJsonString(out, label);
    out.write(']');
}

static void streamOptions(Print& out) {
    // Schema option arrays are sent before fields so the browser can build select controls without hard-coded enum labels.
    bool firstOptionSet = true;

    beginArrayProp(out, firstOptionSet, "phaseMode");
    bool first = true;
    streamOptionPair(out, first, 1, "1 phase");
    streamOptionPair(out, first, 2, "2 phase");
    streamOptionPair(out, first, 3, "3 phase");
#if MAX_PHASE_MODE >= 4
    streamOptionPair(out, first, 4, "4 phase");
#endif
    out.write(']');

    beginArrayProp(out, firstOptionSet, "motorTopology");
    first = true;
    streamOptionPair(out, first, MOTOR_TOPOLOGY_CUSTOM, "Custom tuned phases");
    streamOptionPair(out, first, MOTOR_TOPOLOGY_TWIN_PHASE_SYNCHRONOUS, "Twin-phase synchronous");
    streamOptionPair(out, first, MOTOR_TOPOLOGY_THREE_PHASE, "Three-phase sine");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "filterType");
    first = true;
    streamOptionPair(out, first, FILTER_NONE, "None");
    streamOptionPair(out, first, FILTER_IIR, "IIR");
    streamOptionPair(out, first, FILTER_FIR, "FIR");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "firProfile");
    first = true;
    streamOptionPair(out, first, FIR_GENTLE, "Gentle");
    streamOptionPair(out, first, FIR_MEDIUM, "Medium");
    streamOptionPair(out, first, FIR_AGGRESSIVE, "Aggressive");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "softStartCurve");
    first = true;
    streamOptionPair(out, first, 0, "Linear");
    streamOptionPair(out, first, 1, "Log");
    streamOptionPair(out, first, 2, "Exp");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "rampType");
    first = true;
    streamOptionPair(out, first, RAMP_LINEAR, "Linear");
    streamOptionPair(out, first, RAMP_SCURVE, "S-curve");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "brakeMode");
    first = true;
    streamOptionPair(out, first, BRAKE_OFF, "Off");
    streamOptionPair(out, first, BRAKE_PULSE, "Pulse");
    streamOptionPair(out, first, BRAKE_RAMP, "Ramp");
    streamOptionPair(out, first, BRAKE_SOFT_STOP, "Soft stop");
    out.write(']');

#if CLOSED_LOOP_SPEED_ENABLE
    beginArrayProp(out, firstOptionSet, "closedLoopControlMode");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_CONTROL_MONITOR, "Monitor");
    streamOptionPair(out, first, CLOSED_LOOP_CONTROL_CORRECT, "Correct");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopSensorMode");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_SENSOR_PULSE, "Pulse tach");
    streamOptionPair(out, first, CLOSED_LOOP_SENSOR_QUADRATURE, "Quadrature");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopPulseEdge");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_EDGE_RISING, "Rising");
    streamOptionPair(out, first, CLOSED_LOOP_EDGE_FALLING, "Falling");
    streamOptionPair(out, first, CLOSED_LOOP_EDGE_CHANGE, "Change");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopQuadratureMode");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_QUAD_X1, "x1");
    streamOptionPair(out, first, CLOSED_LOOP_QUAD_X2, "x2");
    streamOptionPair(out, first, CLOSED_LOOP_QUAD_X4, "x4");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopFaultAction");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_FAULT_IGNORE, "Ignore");
    streamOptionPair(out, first, CLOSED_LOOP_FAULT_WARN, "Warn");
    streamOptionPair(out, first, CLOSED_LOOP_FAULT_STOP, "Stop");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopDropoutAction");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_DROPOUT_OPEN_LOOP, "Open loop");
    streamOptionPair(out, first, CLOSED_LOOP_DROPOUT_HOLD, "Hold correction");
    streamOptionPair(out, first, CLOSED_LOOP_DROPOUT_STOP, "Stop");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopRampMode");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_RAMP_DISABLED, "Off");
    streamOptionPair(out, first, CLOSED_LOOP_RAMP_TRACK, "Track ramp");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopPitchTargetMode");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_PITCH_TARGET_FIXED, "Fixed target");
    streamOptionPair(out, first, CLOSED_LOOP_PITCH_TARGET_FOLLOW, "Follow pitch");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "closedLoopAmpRecoveryMode");
    first = true;
    streamOptionPair(out, first, CLOSED_LOOP_AMP_RECOVERY_OFF, "Off");
    streamOptionPair(out, first, CLOSED_LOOP_AMP_RECOVERY_WARN, "Warn");
    streamOptionPair(out, first, CLOSED_LOOP_AMP_RECOVERY_RESTORE, "Restore full amplitude");
    out.write(']');
#endif

    beginArrayProp(out, firstOptionSet, "screensaverMode");
    first = true;
    streamOptionPair(out, first, SAVER_BOUNCE, "Bounce");
    streamOptionPair(out, first, SAVER_MATRIX, "Matrix");
    streamOptionPair(out, first, SAVER_LISSAJOUS, "Lissajous");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "displaySleepDelay");
    first = true;
    streamOptionPair(out, first, 0, "Off");
    streamOptionPair(out, first, 1, "10 sec");
    streamOptionPair(out, first, 2, "20 sec");
    streamOptionPair(out, first, 3, "30 sec");
    streamOptionPair(out, first, 4, "1 min");
    streamOptionPair(out, first, 5, "5 min");
    streamOptionPair(out, first, 6, "10 min");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "bootSpeed");
    first = true;
    streamOptionPair(out, first, 0, "33 RPM");
    streamOptionPair(out, first, 1, "45 RPM");
    streamOptionPair(out, first, 2, "78 RPM");
    streamOptionPair(out, first, 3, "Last used");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "netMode");
    first = true;
    streamOptionPair(out, first, NETWORK_MODE_AP, "Setup AP");
    streamOptionPair(out, first, NETWORK_MODE_STA, "Station");
    streamOptionPair(out, first, NETWORK_MODE_STA_AP, "Station + setup AP");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "standbyMode");
    first = true;
    streamOptionPair(out, first, NETWORK_STANDBY_NETWORK, "Network standby");
    streamOptionPair(out, first, NETWORK_STANDBY_ECO, "Eco standby");
    out.write(']');

    beginArrayProp(out, firstOptionSet, "homePage");
    first = true;
    streamOptionPair(out, first, WEB_HOME_DASHBOARD, "Dashboard");
    streamOptionPair(out, first, WEB_HOME_CONTROL, "Control");
    streamOptionPair(out, first, WEB_HOME_SETTINGS, "Settings");
    streamOptionPair(out, first, WEB_HOME_CALIBRATE, "Calibrate");
    streamOptionPair(out, first, WEB_HOME_NETWORK, "Network");
    streamOptionPair(out, first, WEB_HOME_PRESETS, "Presets");
    streamOptionPair(out, first, WEB_HOME_BENCH, "Bench");
    streamOptionPair(out, first, WEB_HOME_DIAGNOSTICS, "Diagnostics");
    streamOptionPair(out, first, WEB_HOME_ERRORS, "Errors");
    out.write(']');
}

static bool streamSchemaFieldBase(Print& out,
                                  bool& first,
                                  const char* key,
                                  const char* label,
                                  const char* type,
                                  const char* help = nullptr,
                                  const char* unit = nullptr,
                                  bool safety = false) {
    // Field schema keys are intentionally short because this endpoint is loaded by memory-constrained browsers over an embedded server.
    writeComma(out, first);
    out.write('{');
    bool fieldFirst = true;
    writeStringProp(out, fieldFirst, "k", key);
    writeStringProp(out, fieldFirst, "l", label);
    writeStringProp(out, fieldFirst, "t", type);
    if (help && help[0]) writeStringProp(out, fieldFirst, "help", help);
    if (unit && unit[0]) writeStringProp(out, fieldFirst, "unit", unit);
    if (safety) writeBoolProp(out, fieldFirst, "safety", true);
    return fieldFirst;
}

static void streamNumberField(Print& out,
                              bool& first,
                              const char* key,
                              const char* label,
                              float minValue,
                              float maxValue,
                              float step,
                              const char* help = nullptr,
                              const char* unit = nullptr,
                              bool safety = false) {
    bool fieldFirst = streamSchemaFieldBase(out, first, key, label, "number", help, unit, safety);
    writeComma(out, fieldFirst);
    writeKey(out, "min");
    writeFloatValue(out, minValue);
    writeComma(out, fieldFirst);
    writeKey(out, "max");
    writeFloatValue(out, maxValue);
    writeComma(out, fieldFirst);
    writeKey(out, "step");
    writeFloatValue(out, step);
    out.write('}');
}

static void streamSelectField(Print& out,
                              bool& first,
                              const char* key,
                              const char* label,
                              const char* optionKey,
                              const char* help = nullptr,
                              bool safety = false) {
    bool fieldFirst = streamSchemaFieldBase(out, first, key, label, "select", help, nullptr, safety);
    writeStringProp(out, fieldFirst, "o", optionKey);
    out.write('}');
}

static void streamCheckboxField(Print& out,
                                bool& first,
                                const char* key,
                                const char* label,
                                const char* help = nullptr,
                                bool safety = false) {
    streamSchemaFieldBase(out, first, key, label, "checkbox", help, nullptr, safety);
    out.write('}');
}

static void streamTextField(Print& out,
                            bool& first,
                            const char* key,
                            const char* label,
                            const char* help = nullptr,
                            uint16_t maxLength = 0,
                            const char* format = nullptr) {
    bool fieldFirst = streamSchemaFieldBase(out, first, key, label, "text", help);
    if (maxLength > 0) writeUIntProp(out, fieldFirst, "maxLength", maxLength);
    if (format && format[0]) writeStringProp(out, fieldFirst, "format", format);
    out.write('}');
}

static void streamPasswordField(Print& out,
                                bool& first,
                                const char* key,
                                const char* label,
                                const char* help = nullptr,
                                uint16_t maxLength = 0,
                                uint8_t minLength = 0) {
    bool fieldFirst = streamSchemaFieldBase(out, first, key, label, "password", help);
    if (maxLength > 0) writeUIntProp(out, fieldFirst, "maxLength", maxLength);
    if (minLength > 0) writeUIntProp(out, fieldFirst, "minLength", minLength);
    out.write('}');
}

static void beginFieldGroup(Print& out, bool& firstGroup, const char* title) {
    writeComma(out, firstGroup);
    out.write('[');
    writeJsonString(out, title);
    out.print(",[");
}

static void endFieldGroup(Print& out) {
    out.print("]]");
}

static void streamGlobalGroups(Print& out) {
    // Groups define web form layout and help text without duplicating labels in the browser JavaScript.
    bool firstGroup = true;
    bool firstField;

    beginFieldGroup(out, firstGroup, "Output Layout and Transitions");
    firstField = true;
    streamSelectField(out, firstField, "motorTopology", "Motor topology", "motorTopology", "Select nominal wiring and tuning context. Raw phase and gain controls remain editable in every topology.", true);
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE && POWER_STAGE_PHASE_ENABLES
    streamSelectField(out, firstField, "phaseMode", "Phase mode", "phaseMode", "Number of active bridge outputs. ENA, ENB, and ENC follow A, A+B, or A+B+C. Reductions apply immediately; newly added enables engage through the next motor-start sequence.", true);
#else
    streamSelectField(out, firstField, "phaseMode", "Phase mode", "phaseMode", "Number of active phase outputs.", true);
#endif
    streamNumberField(out, firstField, "phaseSlewDegreesPerSecond", "Phase slew", 0, 3600, 10, "Maximum rate for live phase-trim changes. Zero applies changes immediately.", "degrees/sec");
    streamNumberField(out, firstField, "gainSlewPercentPerSecond", "Gain slew", 0, 1000, 5, "Maximum rate for live per-channel gain changes. Zero applies changes immediately.", "percent/sec");
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Motor Amplitude");
    firstField = true;
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    streamNumberField(out, firstField, "maxAmplitude", "Maximum modulation", 0, 100, 1, "Upper bridge modulation-depth limit. Increase gradually while monitoring motor and driver current.", "percent", true);
#else
    streamNumberField(out, firstField, "maxAmplitude", "Maximum amplitude", 0, 100, 1, "Upper output amplitude limit.", "percent", true);
#endif
    streamNumberField(out, firstField, "vfBlend", "V/f blend", 0, 100, 1, "How strongly the V/f curve affects output amplitude.", "percent", true);
    streamNumberField(out, firstField, "vfLowFreq", "V/f low frequency", 0, 50, 1, "Low-frequency point on the V/f curve.", "Hz", true);
    streamNumberField(out, firstField, "vfLowLevel", "V/f low level", 0, 100, 1, "Output level at the low-frequency V/f point.", "percent", true);
    streamNumberField(out, firstField, "vfMidFreq", "V/f mid frequency", 0, 100, 1, "Mid-frequency point on the V/f curve.", "Hz", true);
    streamNumberField(out, firstField, "vfMidLevel", "V/f mid level", 0, 100, 1, "Output level at the mid-frequency V/f point.", "percent", true);
    streamNumberField(out, firstField, "vfBaseFreq", "V/f base frequency", MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ, 1, "Frequency at which the V/f curve reaches full output.", "Hz", true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Motor Ramping");
    firstField = true;
    streamSelectField(out, firstField, "rampType", "Ramp type", "rampType", "Acceleration curve used for speed changes.");
    streamSelectField(out, firstField, "softStartCurve", "Soft start curve", "softStartCurve", "Curve used during startup.");
    streamCheckboxField(out, firstField, "smoothSwitching", "Smooth speed switching", "Ramp between speed presets instead of stepping instantly.");
    streamNumberField(out, firstField, "switchRampDuration", "Switch ramp duration", 1, 5, 1, "Duration used when smooth speed switching is enabled.", "sec");
    streamCheckboxField(out, firstField, "autoStart", "Auto start", "Start automatically after waking from standby.", true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Motor Braking");
    firstField = true;
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    streamCheckboxField(out, firstField, "activeBrakingAllowed", "Regenerative braking safe", "Confirm that the DC bus has a verified path for absorbing returned braking energy. This permits the selected active braking mode; it does not select one.", true);
#endif
    streamSelectField(out, firstField, "brakeMode", "Brake mode", "brakeMode", "How the motor is stopped.", true);
    streamNumberField(out, firstField, "brakeDuration", "Brake duration", 0, 10, 0.1f, "Braking or ramp-down duration.", "sec", true);
    streamNumberField(out, firstField, "brakePulseGap", "Brake pulse gap", 0.1f, 2, 0.1f, "Gap between brake pulses.", "sec", true);
    streamNumberField(out, firstField, "brakeStartFreq", "Brake start frequency", 10, 200, 1, "Starting frequency for active braking.", "Hz", true);
    streamNumberField(out, firstField, "brakeStopFreq", "Brake stop frequency", 0, 50, 1, "Final frequency for active braking.", "Hz", true);
    streamNumberField(out, firstField, "softStopCutoff", "Soft stop cutoff", 0, 50, 1, "Frequency below which soft stop disables drive.", "Hz", true);
    endFieldGroup(out);

#if CLOSED_LOOP_SPEED_ENABLE
    beginFieldGroup(out, firstGroup, "Closed Loop Control");
    firstField = true;
    streamCheckboxField(out, firstField, "closedLoopEnabled", "Closed-loop enabled", "Enable feedback correction after the motor reaches stable running state.", true);
    streamSelectField(out, firstField, "closedLoopControlMode", "Control mode", "closedLoopControlMode", "Monitor records RPM without changing frequency. Correct applies bounded feedback correction.", true);
    streamNumberField(out, firstField, "closedLoopTargetRpm33", "33 target RPM", 1, 120, 0.01f, "Feedback target for 33 RPM mode before pitch adjustment.", "RPM", true);
    streamNumberField(out, firstField, "closedLoopTargetRpm45", "45 target RPM", 1, 120, 0.01f, "Feedback target for 45 RPM mode before pitch adjustment.", "RPM", true);
    streamNumberField(out, firstField, "closedLoopTargetRpm78", "78 target RPM", 1, 120, 0.01f, "Feedback target for 78 RPM mode before pitch adjustment.", "RPM", true);
    streamNumberField(out, firstField, "closedLoopUpdateIntervalMs", "Update interval", 20, 1000, 10, "Controller update interval.", "ms", true);
    streamNumberField(out, firstField, "closedLoopFilterAlpha", "RPM filter alpha", 0.01f, 1, 0.01f, "Smoothing factor for measured RPM.", nullptr, true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Closed Loop Sensor");
    firstField = true;
    streamSelectField(out, firstField, "closedLoopSensorMode", "Sensor mode", "closedLoopSensorMode", "Choose pulse tachometer or quadrature feedback input.", true);
    streamNumberField(out, firstField, "closedLoopCountsPerRev", "Counts per revolution", 1, 20000, 1, "Sensor counts per platter revolution after selected decode mode.", "count", true);
    streamSelectField(out, firstField, "closedLoopPulseEdge", "Pulse edge", "closedLoopPulseEdge", "Input edge counted in pulse tach mode.", true);
    streamSelectField(out, firstField, "closedLoopQuadratureMode", "Quadrature decode", "closedLoopQuadratureMode", "Decode density used for A/B quadrature inputs.", true);
    streamCheckboxField(out, firstField, "closedLoopReverseDirection", "Reverse direction", "Invert quadrature direction if the sensor runs backwards.", true);
    streamSelectField(out, firstField, "closedLoopDirectionFaultAction", "Direction fault action", "closedLoopFaultAction", "Action when quadrature feedback reports reverse motion.", true);
    streamNumberField(out, firstField, "closedLoopDebounceUs", "Debounce", 0, 50000, 10, "Minimum accepted time between sensor transitions.", "us", true);
    streamNumberField(out, firstField, "closedLoopTimeoutMs", "Signal timeout", 100, 10000, 100, "Maximum time without a valid count before feedback is considered lost.", "ms", true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Closed Loop Engage");
    firstField = true;
    streamNumberField(out, firstField, "closedLoopEngageDelayMs", "Engage delay", 0, 30000, 100, "Delay after stable running before feedback correction starts.", "ms", true);
    streamCheckboxField(out, firstField, "closedLoopRequireSignalBeforeEngage", "Require signal before engage", "Wait for a valid sensor signal before the controller can apply correction.", true);
    streamCheckboxField(out, firstField, "closedLoopRequireNearTargetBeforeEngage", "Require near target before engage", "Wait until measured speed is near the target before correction is allowed.", true);
    streamNumberField(out, firstField, "closedLoopEngageToleranceRpm", "Engage tolerance", 0.01f, 20, 0.01f, "Maximum RPM error allowed when requiring near-target engagement.", "RPM", true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Closed Loop Ramp");
    firstField = true;
    streamSelectField(out, firstField, "closedLoopRampMode", "Ramp correction", "closedLoopRampMode", "Optional light proportional correction during smooth speed changes.", true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Closed Loop Pitch");
    firstField = true;
    streamSelectField(out, firstField, "closedLoopPitchTargetMode", "Pitch target mode", "closedLoopPitchTargetMode", "Fixed holds the configured RPM target. Follow pitch applies the effective current pitch ratio after frequency limits.", true);
    streamNumberField(out, firstField, "closedLoopPitchSlewRpmPerSec", "Pitch target slew", 0, 200, 0.1f, "Maximum closed-loop target change rate when pitch changes.", "RPM/s", true);
    streamNumberField(out, firstField, "closedLoopPitchResetThresholdRpm", "Pitch reset threshold", 0, 20, 0.1f, "RPM target jump that resets the controller state.", "RPM", true);
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "Closed Loop Safety");
    firstField = true;
    streamSelectField(out, firstField, "closedLoopDropoutAction", "Dropout action", "closedLoopDropoutAction", "Action when the feedback signal is lost after engagement.", true);
    streamNumberField(out, firstField, "closedLoopSaturationTimeMs", "Saturation time", 0, 60000, 100, "Time at correction limit before the saturation action runs. Zero disables it.", "ms", true);
    streamSelectField(out, firstField, "closedLoopSaturationAction", "Saturation action", "closedLoopFaultAction", "Action after correction remains saturated for the configured time.", true);
    streamNumberField(out, firstField, "closedLoopPlausibilityMinRpm", "Minimum plausible RPM", 0, 120, 1, "Lowest measured RPM accepted as plausible. Zero disables the low check.", "RPM", true);
    streamNumberField(out, firstField, "closedLoopPlausibilityMaxRpm", "Maximum plausible RPM", 1, 200, 1, "Highest measured RPM accepted as plausible.", "RPM", true);
    streamSelectField(out, firstField, "closedLoopPlausibilityAction", "Plausibility action", "closedLoopFaultAction", "Action when measured RPM is outside the plausible range.", true);
    streamNumberField(out, firstField, "closedLoopLockTimeoutMs", "Lock timeout", 0, 60000, 100, "Time allowed after engagement to reach lock. Zero disables it.", "ms", true);
    streamSelectField(out, firstField, "closedLoopLockTimeoutAction", "Lock timeout action", "closedLoopFaultAction", "Action when feedback does not lock within the configured time.", true);
    streamSelectField(out, firstField, "closedLoopAmpRecoveryMode", "Amplitude recovery", "closedLoopAmpRecoveryMode", "Warn or restore full amplitude if reduced-amplitude mode cannot hold lock.", true);
    streamNumberField(out, firstField, "closedLoopAmpRecoveryDelayMs", "Amplitude recovery delay", 0, 30000, 100, "Out-of-lock time after amplitude reduction before recovery action runs.", "ms", true);
    endFieldGroup(out);
#endif

#if ENABLE_STANDBY || (OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS)
    beginFieldGroup(out, firstGroup, "Power");
    firstField = true;
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
    streamCheckboxField(out, firstField, "relayActiveHigh", "Relay active high", "Enable when relay boards switch on with a high signal.", true);
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS && ENABLE_STANDBY
    streamCheckboxField(out, firstField, "muteRelayLinkStandby", "Mute relays in standby", "Link mute relay state to standby.", true);
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
    streamCheckboxField(out, firstField, "muteRelayLinkStartStop", "Mute relays on stop", "Mute outputs when the motor is stopped.", true);
    streamNumberField(out, firstField, "powerOnRelayDelay", "Power-on relay delay", 0, 10, 1, "Delay before relays engage after power-on.", "sec", true);
#endif
#if ENABLE_STANDBY
    streamNumberField(out, firstField, "autoStandbyDelay", "Auto standby delay", 0, 60, 1, "Minutes of inactivity before standby. Zero disables it.", "min");
    streamCheckboxField(out, firstField, "autoBoot", "Auto boot to powered state", "Wake to powered state after boot.", true);
#endif
    endFieldGroup(out);
#endif

    beginFieldGroup(out, firstGroup, "Display");
    firstField = true;
    streamNumberField(out, firstField, "displayBrightness", "Display brightness", 0, 255, 1, "OLED contrast or controlled TFT backlight level.");
    streamSelectField(out, firstField, "displaySleepDelay", "Display sleep delay", "displaySleepDelay", "Delay before the display sleeps.");
    streamCheckboxField(out, firstField, "screensaverEnabled", "Screensaver enabled", "Show a screensaver after the sleep delay.");
    streamSelectField(out, firstField, "screensaverMode", "Screensaver mode", "screensaverMode", "Animation shown after the display sleep delay.");
    streamNumberField(out, firstField, "autoDimDelay", "Auto dim delay", 0, 60, 1, "Minutes before dimming. Zero disables it.", "min");
    streamCheckboxField(out, firstField, "showRuntime", "Show runtime", "Include the runtime page in local dashboard cycling.");
    streamCheckboxField(out, firstField, "showCpuDashboard", "Show CPU dashboard", "Expose the CPU load mode on the local and browser dashboards.");
    streamCheckboxField(out, firstField, "showMemoryDashboard", "Show memory dashboard", "Expose the memory usage mode on the local and browser dashboards.");
    streamCheckboxField(out, firstField, "showFlashDashboard", "Show flash dashboard", "Expose the flash and filesystem mode on the local and browser dashboards.");
    streamCheckboxField(out, firstField, "errorDisplayEnabled", "Error display enabled", "Show errors on the local display.");
    streamNumberField(out, firstField, "errorDisplayDuration", "Error display duration", 1, 60, 1, "How long local error messages stay visible.", "sec");
    endFieldGroup(out);

    beginFieldGroup(out, firstGroup, "System");
    firstField = true;
    streamCheckboxField(out, firstField, "reverseEncoder", "Reverse encoder", "Invert main encoder direction.");
    streamNumberField(out, firstField, "pitchStepSize", "Pitch step size", 0.01f, 1, 0.01f, "Pitch adjustment step size.", "Hz");
    streamCheckboxField(out, firstField, "pitchResetOnStop", "Pitch reset on stop", "Reset pitch after stopping.");
    streamCheckboxField(out, firstField, "enable78rpm", "Enable 78 RPM", "Expose and allow 78 RPM mode.");
#if AMP_MONITOR_ENABLE
    streamNumberField(out, firstField, "ampTempWarnC", "Amplifier warning temperature", AMP_TEMP_MIN_C, AMP_TEMP_MAX_C, 1, "Temperature that logs a non-critical amplifier thermal warning.", "C", true);
    streamNumberField(out, firstField, "ampTempShutdownC", "Amplifier shutdown temperature", AMP_TEMP_MIN_C, AMP_TEMP_MAX_C, 1, "Temperature that immediately stops the motor and latches amplifier thermal shutdown.", "C", true);
#endif
    streamSelectField(out, firstField, "bootSpeed", "Boot speed", "bootSpeed", "Speed selected at startup.");
    endFieldGroup(out);
}

static void streamSpeedFields(Print& out) {
    // Speed field definitions apply to each speed tab. Per-speed values are provided separately by /api/settings.
    bool firstField = true;
    streamNumberField(out, firstField, "frequency", "Frequency", MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ, 0.1f, "Nominal drive frequency for this speed.", "Hz", true);
    streamNumberField(out, firstField, "minFrequency", "Minimum frequency", MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ, 0.1f, "Lower pitch/frequency limit for this speed.", "Hz", true);
    streamNumberField(out, firstField, "maxFrequency", "Maximum frequency", MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ, 0.1f, "Upper pitch/frequency limit for this speed.", "Hz", true);
    streamNumberField(out, firstField, "phase0", "Phase 1 offset", -360, 360, 0.1f, "Phase 1 offset from reference.", "deg", true);
    streamNumberField(out, firstField, "phase1", "Phase 2 offset", -360, 360, 0.1f, "Phase 2 offset from reference.", "deg", true);
    streamNumberField(out, firstField, "phase2", "Phase 3 offset", -360, 360, 0.1f, "Phase 3 offset from reference.", "deg", true);
    streamNumberField(out, firstField, "phase3", "Phase 4 offset", -360, 360, 0.1f, "Phase 4 offset from reference.", "deg", true);
    streamNumberField(out, firstField, "gain0", "Channel 1 gain", 50, 150, 1, "Per-speed output balance trim. 100 percent is unity gain.", "percent", true);
    streamNumberField(out, firstField, "gain1", "Channel 2 gain", 50, 150, 1, "Per-speed output balance trim. 100 percent is unity gain.", "percent", true);
    streamNumberField(out, firstField, "gain2", "Channel 3 gain", 50, 150, 1, "Per-speed output balance trim. 100 percent is unity gain.", "percent", true);
    streamNumberField(out, firstField, "gain3", "Channel 4 gain", 50, 150, 1, "Per-speed output balance trim. 100 percent is unity gain.", "percent", true);
    streamNumberField(out, firstField, "softStartDuration", "Soft start duration", 0, 10, 0.1f, "Startup ramp duration for this speed.", "sec", true);
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    streamNumberField(out, firstField, "reducedAmplitude", "Reduced modulation", 10, 100, 1, "Running bridge modulation depth after the startup delay.", "percent", true);
#else
    streamNumberField(out, firstField, "reducedAmplitude", "Reduced amplitude", 10, 100, 1, "Running amplitude after startup delay.", "percent", true);
#endif
    streamNumberField(out, firstField, "amplitudeDelay", "Amplitude delay", 0, 60, 1, "Delay before reducing amplitude.", "sec", true);
    streamNumberField(out, firstField, "startupKick", "Startup kick multiplier", 1, 4, 1, "Temporary startup torque multiplier.", "x", true);
    streamNumberField(out, firstField, "startupKickDuration", "Startup kick duration", 0, 15, 1, "How long startup kick stays active.", "sec", true);
    streamNumberField(out, firstField, "startupKickRampDuration", "Startup kick ramp", 0, 15, 0.1f, "Ramp-out duration for startup kick.", "sec", true);
    streamSelectField(out, firstField, "filterType", "Filter type", "filterType", "Digital smoothing filter for speed changes.");
    streamNumberField(out, firstField, "iirAlpha", "IIR alpha", 0.01f, 0.99f, 0.01f, "IIR smoothing coefficient.");
    streamSelectField(out, firstField, "firProfile", "FIR profile", "firProfile", "FIR smoothing profile.");
#if CLOSED_LOOP_SPEED_ENABLE
    streamNumberField(out, firstField, "closedLoopDeadbandRpm", "Closed-loop deadband", 0, 5, 0.01f, "RPM error band ignored by the controller for this speed.", "RPM", true);
    streamNumberField(out, firstField, "closedLoopLockToleranceRpm", "Closed-loop lock tolerance", 0.01f, 5, 0.01f, "RPM tolerance used to declare lock for this speed.", "RPM", true);
    streamNumberField(out, firstField, "closedLoopLockTimeMs", "Closed-loop lock time", 0, 30000, 100, "Time inside tolerance before lock is reported for this speed.", "ms", true);
    streamNumberField(out, firstField, "closedLoopKp", "Closed-loop Kp", 0, 20, 0.01f, "Proportional correction gain for this speed.", nullptr, true);
    streamNumberField(out, firstField, "closedLoopKi", "Closed-loop Ki", 0, 20, 0.01f, "Integral correction gain for this speed.", nullptr, true);
    streamNumberField(out, firstField, "closedLoopKd", "Closed-loop Kd", 0, 20, 0.01f, "Derivative correction gain for this speed.", nullptr, true);
    streamNumberField(out, firstField, "closedLoopIntegralLimitHz", "Closed-loop integral limit", 0, 50, 0.1f, "Maximum integral contribution for this speed.", "Hz", true);
    streamNumberField(out, firstField, "closedLoopCorrectionLimitHz", "Closed-loop correction limit", 0, 100, 0.1f, "Maximum feedback correction for this speed.", "Hz", true);
    streamNumberField(out, firstField, "closedLoopSlewLimitHzPerSec", "Closed-loop slew limit", 0, 100, 0.1f, "Maximum correction change rate for this speed.", "Hz/s", true);
    streamNumberField(out, firstField, "closedLoopRampKp", "Closed-loop ramp Kp", 0, 5, 0.01f, "Ramp-tracking proportional gain for this speed.", nullptr, true);
    streamNumberField(out, firstField, "closedLoopRampCorrectionLimitHz", "Closed-loop ramp limit", 0, 20, 0.1f, "Maximum ramp-tracking correction for this speed.", "Hz", true);
#endif
}

static void streamNetworkFields(Print& out) {
    // Network fields are exposed separately so the setup page and full UI can share validation rules and labels.
    bool firstField = true;
    streamCheckboxField(out, firstField, "enabled", "Wi-Fi enabled", "Turn Wi-Fi features on for this board.");
    streamSelectField(out, firstField, "mode", "Connection mode", "netMode", "Choose setup AP, Wi-Fi client, or both.");
    streamTextField(out, firstField, "hostname", "Hostname", "Local network host name.", NETWORK_HOSTNAME_MAX);
    streamTextField(out, firstField, "ssid", "Network SSID", "Wi-Fi network name.", NETWORK_SSID_MAX);
    streamCheckboxField(out, firstField, "hiddenSsid", "Hidden SSID", "Connect even when the network does not advertise its name.");
    streamPasswordField(out, firstField, "password", "Network password", "Leave blank to keep the saved password.", NETWORK_PASSWORD_MAX, 8);
    streamCheckboxField(out, firstField, "dhcp", "Use DHCP", "Automatically request an IP address.");
    streamTextField(out, firstField, "staticIp", "Static IP", "Used when DHCP is off.", 15, "ip");
    streamTextField(out, firstField, "gateway", "Gateway", "Used when DHCP is off.", 15, "ip");
    streamTextField(out, firstField, "subnet", "Subnet mask", "Used when DHCP is off.", 15, "ip");
    streamTextField(out, firstField, "dns", "DNS server", "Used when DHCP is off.", 15, "ip");
    streamCheckboxField(out, firstField, "apFallback", "Setup AP fallback", "Reopen setup AP when Wi-Fi fails.");
    streamSelectField(out, firstField, "standbyMode", "Standby mode", "standbyMode", "Network standby keeps Wi-Fi active while the controller is in standby. Eco standby turns Wi-Fi off during standby and reconnects on physical wake.");
    streamTextField(out, firstField, "apSsid", "Setup AP SSID", "Name of the setup network.", NETWORK_SSID_MAX);
    streamPasswordField(out, firstField, "apPassword", "Setup AP password", "Blank keeps the saved password. Use the saved-credential control to remove it and make the setup network open.", NETWORK_PASSWORD_MAX, 8);
    streamNumberField(out, firstField, "apChannel", "Setup AP channel", 1, 13, 1, "Wi-Fi channel used by the setup AP.");
    streamCheckboxField(out, firstField, "readOnlyMode", "Read-only guest mode", "When enabled, dashboard/status stay visible but controls and settings require the web PIN.");
    streamCheckboxField(out, firstField, "deviceLockEnabled", "Device UI lock", "Require the shared PIN before entering the local settings menu and before browser or serial writes.");
    streamPasswordField(out, firstField, "webPin", "Shared PIN", "Leave blank to keep the saved PIN. Use 4 to 8 characters.", NETWORK_WEB_PIN_MAX, 4);
    streamSelectField(out, firstField, "webHomePage", "Web home page", "homePage", "Default page shown when the local browser interface opens.");
}

static void streamSchema(Print& out) {
    // Stream the schema directly rather than constructing a large JsonDocument.
    out.write('{');
    bool first = true;
    writeIntProp(out, first, "settingsSchemaVersion", SETTINGS_SCHEMA_VERSION);
    writeIntProp(out, first, "networkSchemaVersion", NETWORK_CONFIG_VERSION);

    beginArrayProp(out, first, "speedNames");
    writeJsonString(out, "33 RPM");
    out.write(',');
    writeJsonString(out, "45 RPM");
    out.write(',');
    writeJsonString(out, "78 RPM");
    out.write(']');

    beginObjectProp(out, first, "options");
    streamOptions(out);
    out.write('}');

    beginArrayProp(out, first, "globalGroups");
    streamGlobalGroups(out);
    out.write(']');

    beginArrayProp(out, first, "speedFields");
    streamSpeedFields(out);
    out.write(']');

    beginArrayProp(out, first, "networkFields");
    streamNetworkFields(out);
    out.write(']');

    out.write('}');
}

static bool presetSlotExists(int slot) {
    // Preset file names use zero-based slot indexes.
    char path[24];
    snprintf(path, sizeof(path), "/preset_%d.bin", slot);
    if (LittleFS.exists(path)) return true;
    snprintf(path, sizeof(path), "/preset_%d.bin.bak", slot);
    return LittleFS.exists(path);
}

void ControlRoomListener::begin() {
    begin(port());
}

void ControlRoomListener::begin(uint16_t port) {
    WiFiServer::begin(port);
    if (_listen_pcb) tcp_accept(_listen_pcb, acceptOnLocalInterface);
}

err_t ControlRoomListener::acceptOnLocalInterface(void* listener, tcp_pcb* client, err_t error) {
    if (error != ERR_OK) return error;
    // lwIP also accepts a packet addressed to any other local interface.
    // Require the destination address to belong to the incoming interface.
    const netif* input = ip_current_input_netif();
    if (!input || !ip4_addr_cmp(ip_2_ip4(&client->local_ip), netif_ip4_addr(input))) {
        tcp_abort(client);
        return ERR_ABRT;
    }
    tcp_bind_netif(client, input);
    return static_cast<ControlRoomListener*>(static_cast<WiFiServer*>(listener))->_accept(client, error);
}

int ControlRoomServer::takeBodyLength() {
    int length = _clientContentLength;
    _clientContentLength = 0;
    return length;
}

WebInterface::WebInterface()
    : _server(IPAddress(0, 0, 0, 0), 80),
      _started(false),
      _authExpiresMs(0),
      _authBlockedUntilMs(0),
      _authFailedAttempts(0),
      _rawBody(nullptr),
      _rawBodyLength(0),
      _rawBodyError(0) {
    _authToken[0] = 0;
    _authPin[0] = 0;
}

void WebInterface::begin() {
    // The server is started even if Wi-Fi is currently disabled; update() only handles clients when NetworkManager reports an available connection/AP.
    setupRoutes();
    _server.begin();
    _started = true;
}

void WebInterface::update() {
    // Keep this non-blocking; it runs from Core 0 alongside motor/UI work.
    if (_started && networkManager.isServerAvailable()) {
        _server.handleClient();
    }
}

bool WebInterface::isStarted() const {
    return _started;
}

void WebInterface::setupRoutes() {
    // POST routes that need JSON bodies use RawJsonRequestHandler so large bodies can be collected safely before the handler runs.
    _server.collectHeaders("X-TTControl-Token", "Content-Type", "Origin", "Host", "Sec-Fetch-Site");
    auto rawBody = [this]() { handleRawBody(); };
    _server.on("/", HTTP_GET, [this]() { handleRoot(); });
    _server.on("/api/auth", HTTP_GET, [this]() { handleAuthGet(); });
    _server.addHandler(new RawJsonRequestHandler("/api/auth", [this]() { handleAuthPost(); }, rawBody));
    _server.on("/api/preferences", HTTP_GET, [this]() { handlePreferencesGet(); });
    _server.addHandler(new RawJsonRequestHandler("/api/preferences", [this]() { handlePreferencesPost(); }, rawBody));
    _server.on("/api/schema", HTTP_GET, [this]() { handleSchemaGet(); });
    _server.on("/api/status", HTTP_GET, [this]() { handleStatus(); });
    _server.on("/api/events", HTTP_GET, [this]() { handleEventsGet(); });
    _server.on("/api/settings", HTTP_GET, [this]() { handleSettingsGet(); });
    _server.addHandler(new RawJsonRequestHandler("/api/settings", [this]() { handleSettingsPost(); }, rawBody));
    _server.addHandler(new RawJsonRequestHandler("/api/control", [this]() { handleControl(); }, rawBody));
    _server.on("/api/network", HTTP_GET, [this]() { handleNetworkGet(); });
    _server.addHandler(new RawJsonRequestHandler("/api/network", [this]() { handleNetworkPost(); }, rawBody));
    _server.on("/api/network/scan", HTTP_GET, [this]() { handleNetworkScan(); });
    _server.on("/api/diagnostics", HTTP_GET, [this]() { handleDiagnosticsGet(); });
    _server.on("/api/presets", HTTP_GET, [this]() { handlePresetsGet(); });
    _server.addHandler(new RawJsonRequestHandler("/api/preset", [this]() { handlePresetPost(); }, rawBody));
    _server.on("/api/errors", HTTP_GET, [this]() { handleErrorsGet(); });
    _server.addHandler(new RawJsonRequestHandler("/api/errors", [this]() { handleErrorsPost(); }, rawBody));
    _server.onNotFound([this]() { handleNotFound(); });
}

void WebInterface::sendJson(int code, JsonDocument& doc) {
    // Most JSON responses are no-store so dashboards and settings do not use stale browser cache data.
    addCommonSecurityHeaders();
    _server.sendHeader("Cache-Control", "no-store");
    _server.setContentLength(measureJson(doc));
    _server.send(code, "application/json", "", 0);
    ServerBufferedPrint out(_server);
    serializeJson(doc, out);
    out.flush();
    releaseRawBody();
}

void WebInterface::sendStaticHtml(PGM_P content, size_t contentLength) {
    // Stream HTML from flash in chunks. The raw string constants are never copied into a heap String.
    addCommonSecurityHeaders();
    _server.sendHeader("Content-Security-Policy", "default-src 'self'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'; img-src 'self' data:; object-src 'none'; frame-ancestors 'none'; base-uri 'none'; form-action 'self'");
    _server.sendHeader("Cache-Control", "no-store");
    _server.setContentLength(contentLength);
    _server.send(200, "text/html", "", 0);
    size_t offset = 0;
    while (offset < contentLength) {
        size_t count = contentLength - offset;
        if (count > WEB_RESPONSE_CHUNK_BYTES) count = WEB_RESPONSE_CHUNK_BYTES;
        _server.sendContent_P(content + offset, count);
        offset += count;
        yield();
    }
}

void WebInterface::addCommonSecurityHeaders() {
    _server.sendHeader("X-TTControl-API-Version", WEB_API_VERSION);
    _server.sendHeader("X-Content-Type-Options", "nosniff");
    _server.sendHeader("X-Frame-Options", "DENY");
    _server.sendHeader("Referrer-Policy", "no-referrer");
}

void WebInterface::sendError(int code, const char* message) {
    JsonDocument doc;
    doc["ok"] = false;
    doc["error"] = message;
    sendJson(code, doc);
}

bool WebInterface::parseBody(JsonDocument& doc) {
    // POST handlers call this once. It owns cleanup of the raw body buffer.
    if (rejectCrossOriginWrite()) return false;

    String contentType = _server.header("Content-Type");
    int separator = contentType.indexOf(';');
    if (separator >= 0) contentType.remove(separator);
    contentType.trim();
    if (!contentType.equalsIgnoreCase("application/json")) {
        sendError(415, "Content-Type must be application/json");
        return false;
    }

    if (_rawBodyError == 413) {
        sendError(413, "Request body is too large");
        return false;
    }
    if (_rawBodyError == 408) {
        sendError(408, "Request body timed out");
        return false;
    }
    if (_rawBodyError == 503) {
        sendError(503, "Not enough memory to receive the request");
        return false;
    }
    if (_rawBodyLength == 0 || !_rawBody) {
        sendError(400, "Missing request body");
        return false;
    }

    JsonBodyReader reader(_rawBody, _rawBodyLength);
    DeserializationError error = deserializeJson(doc, reader);
    bool trailingData = !reader.onlyWhitespaceRemains();
    releaseRawBody();
    if (error) {
        sendError(400, error.c_str());
        return false;
    }

    if (trailingData || !doc.is<JsonObject>()) {
        sendError(400, "JSON request body must contain one object");
        return false;
    }

    return true;
}

void WebInterface::handleRawBody() {
    // The Arduino-Pico raw reader waits for a full chunk even at the end of
    // a short body. Consume exactly Content-Length here so it skips that wait.
    releaseRawBody();
    int length = _server.takeBodyLength();
    if (length == 0) return;
    if (length < 0 || (size_t)length > WEB_JSON_BODY_MAX_BYTES) {
        _rawBodyError = 413;
        return;
    }

    _rawBody = (char*)malloc(length);
    if (!_rawBody) {
        _rawBodyError = 503;
        return;
    }

    WiFiClient& client = _server.client();
    uint32_t start = millis();
    while (_rawBodyLength < (size_t)length) {
        if (!client.connected() || millis() - start >= WEB_BODY_TIMEOUT_MS) {
            releaseRawBody();
            _rawBodyError = 408;
            return;
        }
        if (client.available()) {
            int read = client.read((uint8_t*)_rawBody + _rawBodyLength, length - _rawBodyLength);
            if (read > 0) _rawBodyLength += read;
        } else {
            yield();
        }
    }
}

void WebInterface::releaseRawBody() {
    free(_rawBody);
    _rawBody = nullptr;
    _rawBodyLength = 0;
    _rawBodyError = 0;
}

bool WebInterface::isOpenSetupRequest() {
    // Open setup AP is intentionally restricted to network configuration only. Requests arriving on the AP's local IP are treated as setup-mode requests.
    return networkManager.isSetupApOpen() && _server.client().localIP() == WiFi.softAPIP();
}

bool WebInterface::rejectOpenSetupAccess() {
    if (!isOpenSetupRequest()) return false;
    sendError(403, "Open setup mode only allows Wi-Fi configuration");
    return true;
}

bool WebInterface::isLocalBrowserHost(const String& host) {
    String name = host;
    if (name.endsWith(":80")) name.remove(name.length() - 3);
    if (name == _server.client().localIP().toString()) return true;

    // Accept the DHCP hostname as a local DNS label. An arbitrary external
    // domain could point at this device through DNS rebinding.
    const char* hostname = networkManager.getConfig().hostname;
    for (const char* ch = hostname; *ch; ch++) {
        if (!((*ch >= 'a' && *ch <= 'z') || (*ch >= 'A' && *ch <= 'Z') ||
              (*ch >= '0' && *ch <= '9') || *ch == '-')) return false;
    }
    return hostname[0] && (name.equalsIgnoreCase(hostname) || name.equalsIgnoreCase(String(hostname) + ".local"));
}

bool WebInterface::rejectCrossOriginWrite() {
    // Keep origin-less local API clients compatible. For browser requests,
    // verify the local authority as well as matching Origin to Host.
    String origin = _server.header("Origin");
    String site = _server.header("Sec-Fetch-Site");
    if (origin.length() == 0 && site.length() == 0) return false;

    String host = _server.header("Host");
    host.trim();
    origin.trim();
    while (origin.endsWith("/")) origin.remove(origin.length() - 1);
    if (origin.endsWith(":80")) origin.remove(origin.length() - 3);
    if (host.endsWith(":80")) host.remove(host.length() - 3);
    if (site != "cross-site" && site != "same-site" && isLocalBrowserHost(host) &&
        (origin.length() == 0 || origin.equalsIgnoreCase(String("http://") + host))) return false;

    sendError(403, "Cross-origin write rejected");
    return true;
}

bool WebInterface::hasWriteAccess(bool refreshExpiry) {
    // Only deliberate writes refresh the inactivity deadline. Status polling must not keep an unattended browser session unlocked forever.
    if (!networkManager.isWebAccessLocked()) {
        clearAuthToken();
        return true;
    }
    uint32_t now = millis();
    if (_authToken[0] == 0 || !deadlinePending(now, _authExpiresMs) ||
        networkManager.isDeviceLocked() || strcmp(_authPin, networkManager.getConfig().webPin) != 0) {
        clearAuthToken();
        return false;
    }
    String token = _server.header("X-TTControl-Token");
    if (token.length() == 0) return false;
    if (strcmp(token.c_str(), _authToken) != 0) return false;
    if (refreshExpiry) _authExpiresMs = now + WEB_AUTH_SESSION_MS;
    return true;
}

bool WebInterface::requireWriteAccess() {
    if (hasWriteAccess(true)) return false;
    sendError(401, "PIN unlock required");
    return true;
}

void WebInterface::clearAuthToken() {
    _authToken[0] = 0;
    memset(_authPin, 0, sizeof(_authPin));
    _authExpiresMs = 0;
}

void WebInterface::issueAuthToken() {
    // Arduino-Pico uses the RP2350 true RNG or its RP2040 hardware-derived
    // random source, avoiding predictable millis-based session tokens.
    uint32_t a = rp2040.hwrand32();
    uint32_t b = rp2040.hwrand32();
    snprintf(_authToken, sizeof(_authToken), "%08lx%08lx", (unsigned long)a, (unsigned long)b);
    _authExpiresMs = millis() + WEB_AUTH_SESSION_MS;
    memcpy(_authPin, networkManager.getConfig().webPin, sizeof(_authPin));
}

void WebInterface::handleRoot() {
    if (isOpenSetupRequest()) {
        handleSetupRoot();
        return;
    }

    sendStaticHtml(INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

void WebInterface::handleSetupRoot() {
    String host = _server.header("Host");
    if (host.length() && !isLocalBrowserHost(host)) {
        addCommonSecurityHeaders();
        _server.sendHeader("Cache-Control", "no-store");
        _server.sendHeader("Location", String("http://") + _server.client().localIP().toString() + "/");
        _server.send(302, "text/plain", "");
        return;
    }
    sendStaticHtml(SETUP_HTML, sizeof(SETUP_HTML) - 1);
}

void WebInterface::handleAuthGet() {
    if (rejectOpenSetupAccess()) return;

    JsonDocument doc;
    const NetworkConfig& c = networkManager.getConfig();
    doc["required"] = networkManager.isWebAccessLocked();
    doc["readOnlyMode"] = c.readOnlyMode;
    doc["deviceLockEnabled"] = c.deviceLockEnabled;
    doc["deviceLocked"] = networkManager.isDeviceLocked();
    doc["pinSet"] = c.webPin[0] != 0;
    doc["unlocked"] = hasWriteAccess();
    doc["expiresMs"] = _authExpiresMs;
    sendJson(200, doc);
}

void WebInterface::handleAuthPost() {
    // Login/logout is blocked on an open setup AP. Setup mode should only accept network configuration, not control unlocks.
    if (rejectOpenSetupAccess()) return;

    JsonDocument doc;
    if (!parseBody(doc)) return;

    const char* action = jsonText(doc["action"]);
    if (!doc["action"].isNull() && (!action || strcmp(action, "logout") != 0)) {
        sendError(400, "Unknown authentication action");
        return;
    }
    if (action) {
        if (requireWriteAccess()) return;
        clearAuthToken();
        networkManager.lockDevice();
        handleAuthGet();
        return;
    }

    if (!networkManager.isWebAccessLocked()) {
        clearAuthToken();
        handleAuthGet();
        return;
    }

    uint32_t now = millis();
    if (deadlinePending(now, _authBlockedUntilMs)) {
        uint32_t waitSeconds = (_authBlockedUntilMs - now + 999UL) / 1000UL;
        char retryAfter[12];
        snprintf(retryAfter, sizeof(retryAfter), "%lu", (unsigned long)waitSeconds);
        _server.sendHeader("Retry-After", retryAfter);
        sendError(429, "Too many PIN attempts; try again shortly");
        return;
    }

    const char* pin = jsonText(doc["pin"]);
    if (!networkManager.verifyWebPin(pin)) {
        if (_authFailedAttempts < 10) _authFailedAttempts++;
        uint8_t shift = _authFailedAttempts > 6 ? 6 : _authFailedAttempts;
        uint32_t backoffMs = 1000UL << shift;
        if (backoffMs > WEB_AUTH_MAX_BACKOFF_MS) backoffMs = WEB_AUTH_MAX_BACKOFF_MS;
        _authBlockedUntilMs = now + backoffMs;
        sendError(401, "Incorrect PIN");
        return;
    }

    _authFailedAttempts = 0;
    _authBlockedUntilMs = 0;
    networkManager.unlockDevice(pin);
    issueAuthToken();
    const NetworkConfig& c = networkManager.getConfig();
    JsonDocument out;
    out["required"] = true;
    out["readOnlyMode"] = c.readOnlyMode;
    out["deviceLockEnabled"] = c.deviceLockEnabled;
    out["deviceLocked"] = networkManager.isDeviceLocked();
    out["pinSet"] = true;
    out["unlocked"] = true;
    out["token"] = _authToken;
    out["expiresMs"] = _authExpiresMs;
    sendJson(200, out);
}

void WebInterface::handlePreferencesGet() {
    if (rejectOpenSetupAccess()) return;

    JsonDocument doc;
    const NetworkConfig& c = networkManager.getConfig();
    doc["homePage"] = c.webHomePage;
    sendJson(200, doc);
}

void WebInterface::handlePreferencesPost() {
    if (rejectOpenSetupAccess()) return;
    if (requireWriteAccess()) return;

    JsonDocument doc;
    if (!parseBody(doc)) return;

    NetworkConfig& c = networkManager.getConfig();
    uint8_t previousHomePage = c.webHomePage;
    beginJsonMutation();
    setByte(doc.as<JsonObject>(), "homePage", c.webHomePage, 0, WEB_HOME_PAGE_COUNT - 1);
    if (!jsonMutationValid) {
        c.webHomePage = previousHomePage;
        sendError(400, jsonMutationError);
        return;
    }
    if (!networkManager.save()) {
        c.webHomePage = previousHomePage;
        sendError(500, "Failed to save web preference");
        return;
    }
    handlePreferencesGet();
}

void WebInterface::handleSchemaGet() {
    if (rejectOpenSetupAccess()) return;

    // Measure first so the client receives a normal Content-Length response.
    CountingPrint counter;
    streamSchema(counter);

    addCommonSecurityHeaders();
    _server.sendHeader("Cache-Control", "no-store");
    _server.setContentLength(counter.length);
    _server.send(200, "application/json", "", 0);
    ServerBufferedPrint out(_server);
    streamSchema(out);
    out.flush();
}

void WebInterface::populateStatus(JsonDocument& doc) {
    // Fallback status builder used when chunked streaming is unavailable.
    doc["firmware"] = FIRMWARE_VERSION;
    doc["buildDate"] = BUILD_DATE;
    doc["safeMode"] = safeModeActive;
    doc["sessionId"] = errorHandler.getSessionId();

    JsonObject motorJson = doc["motor"].to<JsonObject>();
    motorJson["state"] = motorStateName();
    motorJson["stateCode"] = (int)motor.getState();
    motorJson["running"] = motor.isRunning();
    motorJson["standby"] = motor.isStandby();
    motorJson["speed"] = (int)motor.getSpeed();
    motorJson["speedName"] = speedName(motor.getSpeed());
    motorJson["frequency"] = motor.getCurrentFrequency();
    motorJson["pitch"] = motor.getPitchPercent();
    motorJson["pitchRange"] = motor.getPitchRange();
    motorJson["motionProgress"] = motor.getMotionProgress();
    motorJson["speedRamping"] = motor.isSpeedRamping();
    motorJson["relayTest"] = motor.isRelayTestMode();
    motorJson["outputInterlocked"] = errorHandler.hasCriticalError();
    motorJson["outputBackend"] = powerStage.backendName();
    motorJson["driverEnabled"] = powerStage.isEnabled();
    motorJson["driverEnablePending"] = powerStage.isEnablePending();
    motorJson["driverFault"] = powerStage.hasFault();
    JsonObject outputJson = motorJson["output"].to<JsonObject>();
    outputJson["state"] = powerStage.stateName();
    outputJson["stateCode"] = (int)powerStage.state();
    PowerStageMetrics stageMetrics = powerStage.metrics();
    JsonObject stageMetricsJson = outputJson["metrics"].to<JsonObject>();
    stageMetricsJson["enableAttempts"] = stageMetrics.enableAttempts;
    stageMetricsJson["successfulEnables"] = stageMetrics.successfulEnables;
    stageMetricsJson["faultCount"] = stageMetrics.faultCount;
    stageMetricsJson["wakeFaultCount"] = stageMetrics.wakeFaultCount;
    stageMetricsJson["runningFaultCount"] = stageMetrics.runningFaultCount;
    JsonArray channelsJson = outputJson["channels"].to<JsonArray>();
    SpeedSettings& outputSpeed = settings.getCurrentSpeedSettings();
    for (uint8_t channel = 0; channel < 4; channel++) {
        JsonObject channelJson = channelsJson.add<JsonObject>();
        channelJson["targetPhase"] = outputSpeed.phaseOffset[channel];
        channelJson["appliedPhase"] = waveform.getAppliedPhaseDegrees(channel);
        channelJson["targetGain"] = outputSpeed.channelAmplitude[channel];
        channelJson["appliedGain"] = waveform.getAppliedChannelGainPercent(channel);
        channelJson["headroom"] = waveform.getModulationHeadroomPercent(channel);
        channelJson["clippingCount"] = waveform.getClippingCount(channel);
    }
    PowerStageFaultSnapshot faultSnapshot = powerStage.faultSnapshot();
    JsonObject faultJson = outputJson["lastFault"].to<JsonObject>();
    faultJson["valid"] = faultSnapshot.valid;
    if (faultSnapshot.valid) {
        faultJson["timestampMs"] = faultSnapshot.timestampMs;
        faultJson["originState"] = faultSnapshot.originState;
        faultJson["motorState"] = faultSnapshot.motorState;
        faultJson["speed"] = faultSnapshot.speed;
        faultJson["frequencyHz"] = faultSnapshot.frequencyHz;
        faultJson["bufferFillCount"] = faultSnapshot.bufferFillCount;
        JsonArray faultClips = faultJson["clippingCount"].to<JsonArray>();
        JsonArray faultPhases = faultJson["phaseOffset"].to<JsonArray>();
        JsonArray faultGains = faultJson["channelGain"].to<JsonArray>();
        for (uint8_t channel = 0; channel < 4; channel++) {
            faultClips.add(faultSnapshot.clippingCount[channel]);
            faultPhases.add(faultSnapshot.phaseOffset[channel]);
            faultGains.add(faultSnapshot.channelGain[channel]);
        }
    }
    motorJson["criticalCode"] = (int)errorHandler.getCriticalCode();
    motorJson["criticalMessage"] = errorHandler.getCriticalMessage();
    motorJson["relayStage"] = motor.getRelayTestStage();
    motorJson["relayStageCount"] = motor.getRelayTestStageCount();
#if CLOSED_LOOP_SPEED_ENABLE
    SpeedFeedbackStatus feedback = speedFeedback.getStatus();
    SpeedFeedbackSetupStatus setup = speedFeedback.getSetupStatus();
    JsonObject closedLoop = motorJson["closedLoop"].to<JsonObject>();
    closedLoop["compiled"] = true;
    closedLoop["enabled"] = settings.get().closedLoopEnabled;
    closedLoop["controlMode"] = settings.get().closedLoopControlMode;
    closedLoop["sensorMode"] = settings.get().closedLoopSensorMode;
    closedLoop["active"] = motor.isClosedLoopActive();
    closedLoop["saturated"] = motor.isClosedLoopSaturated();
    closedLoop["ampRecoveryActive"] = motor.isClosedLoopAmpRecoveryActive();
    closedLoop["targetRpm"] = motor.getClosedLoopTargetRpm();
    closedLoop["requestedTargetRpm"] = motor.getClosedLoopRequestedTargetRpm();
    closedLoop["rampTargetRpm"] = motor.getClosedLoopRampTargetRpm();
    closedLoop["referenceTargetRpm"] = motor.getClosedLoopReferenceTargetRpm();
    closedLoop["pitchOffsetRpm"] = motor.getClosedLoopPitchOffsetRpm();
    closedLoop["pitchTargetMode"] = settings.get().closedLoopPitchTargetMode;
    closedLoop["measuredRpm"] = feedback.measuredRpm;
    closedLoop["filteredRpm"] = feedback.filteredRpm;
    closedLoop["rpmError"] = feedback.rpmError;
    closedLoop["correctionHz"] = motor.getClosedLoopCorrectionHz();
    closedLoop["signalValid"] = feedback.signalValid;
    closedLoop["locked"] = feedback.locked;
    closedLoop["direction"] = feedback.direction;
    closedLoop["rawDirection"] = feedback.rawDirection;
    closedLoop["pinAHigh"] = feedback.pinAHigh;
    closedLoop["pinBHigh"] = feedback.pinBHigh;
    closedLoop["count"] = feedback.count;
    closedLoop["countDelta"] = feedback.countDelta;
    closedLoop["invalidTransitions"] = feedback.invalidTransitions;
    closedLoop["debouncedTransitions"] = feedback.debouncedTransitions;
    closedLoop["lastPulseAgeMs"] = feedback.lastPulseAgeMs;
    JsonObject healthJson = closedLoop["health"].to<JsonObject>();
    healthJson["acceptedTransitions"] = feedback.acceptedTransitions;
    healthJson["totalTransitions"] = feedback.totalTransitions;
    healthJson["invalidTransitions"] = feedback.invalidTransitions;
    healthJson["debouncedTransitions"] = feedback.debouncedTransitions;
    healthJson["invalidTransitionPercent"] = feedback.invalidTransitionPercent;
    healthJson["debouncedTransitionPercent"] = feedback.debouncedTransitionPercent;
    healthJson["intervalSamples"] = feedback.intervalSamples;
    healthJson["lastIntervalUs"] = feedback.lastIntervalUs;
    healthJson["minIntervalUs"] = feedback.minIntervalUs;
    healthJson["maxIntervalUs"] = feedback.maxIntervalUs;
    healthJson["averageIntervalUs"] = feedback.averageIntervalUs;
    healthJson["averageJitterUs"] = feedback.averageJitterUs;
    healthJson["averageJitterPercent"] = feedback.averageJitterPercent;
    JsonObject setupJson = closedLoop["setup"].to<JsonObject>();
    setupJson["active"] = setup.active;
    setupJson["pinAHigh"] = setup.pinAHigh;
    setupJson["pinBHigh"] = setup.pinBHigh;
    setupJson["elapsedMs"] = setup.elapsedMs;
    setupJson["countDelta"] = setup.countDelta;
    setupJson["invalidDelta"] = setup.invalidDelta;
    setupJson["debouncedDelta"] = setup.debouncedDelta;
    setupJson["rawDirection"] = setup.rawDirection;
    setupJson["correctedDirection"] = setup.correctedDirection;
    setupJson["suggestedCountsPerRev"] = setup.suggestedCountsPerRev;
    setupJson["suggestedReverseDirection"] = setup.suggestedReverseDirection;
    ClosedLoopTuningStatus tuning = motor.getClosedLoopTuningStatus();
    ClosedLoopMetrics metrics = tuning.metrics;
    JsonObject metricsJson = closedLoop["metrics"].to<JsonObject>();
    metricsJson["sampleCount"] = metrics.sampleCount;
    metricsJson["validSamples"] = metrics.validSamples;
    metricsJson["lockedSamples"] = metrics.lockedSamples;
    metricsJson["validMs"] = metrics.validMs;
    metricsJson["lockedMs"] = metrics.lockedMs;
    metricsJson["saturatedMs"] = metrics.saturatedMs;
    metricsJson["dropoutEvents"] = metrics.dropoutEvents;
    metricsJson["saturationEvents"] = metrics.saturationEvents;
    metricsJson["directionFaultEvents"] = metrics.directionFaultEvents;
    metricsJson["plausibilityEvents"] = metrics.plausibilityEvents;
    metricsJson["lockTimeoutEvents"] = metrics.lockTimeoutEvents;
    metricsJson["ampRecoveryEvents"] = metrics.ampRecoveryEvents;
    metricsJson["errorSignChanges"] = metrics.errorSignChanges;
    metricsJson["averageErrorRpm"] = metrics.averageErrorRpm;
    metricsJson["averageAbsErrorRpm"] = metrics.averageAbsErrorRpm;
    metricsJson["peakAbsErrorRpm"] = metrics.peakAbsErrorRpm;
    metricsJson["lastErrorRpm"] = metrics.lastErrorRpm;
    metricsJson["averageCorrectionHz"] = metrics.averageCorrectionHz;
    JsonObject tuneJson = closedLoop["tuning"].to<JsonObject>();
    tuneJson["active"] = tuning.active;
    tuneJson["step"] = tuning.step;
    tuneJson["stepName"] = tuning.stepName;
    tuneJson["instruction"] = tuning.instruction;
    tuneJson["recommendation"] = tuning.recommendation;
    tuneJson["recommendationAction"] = tuning.recommendationAction;
    tuneJson["canApplyRecommendation"] = tuning.canApplyRecommendation;
    JsonArray trendJson = closedLoop["trend"].to<JsonArray>();
    uint8_t trendCount = motor.getClosedLoopTrendCount();
    for (uint8_t i = 0; i < trendCount; i++) {
        ClosedLoopTrendPoint point;
        if (!motor.getClosedLoopTrendPoint(i, point)) continue;
        JsonObject pointJson = trendJson.add<JsonObject>();
        pointJson["sampleTimeMs"] = point.sampleTimeMs;
        pointJson["targetRpm"] = point.targetRpm;
        pointJson["measuredRpm"] = point.measuredRpm;
        pointJson["errorRpm"] = point.errorRpm;
        pointJson["correctionHz"] = point.correctionHz;
        pointJson["signalValid"] = point.signalValid;
        pointJson["locked"] = point.locked;
    }
#else
    JsonObject closedLoop = motorJson["closedLoop"].to<JsonObject>();
    closedLoop["compiled"] = false;
#endif

    JsonObject runtime = doc["runtime"].to<JsonObject>();
    runtime["session"] = settings.getSessionRuntime();
    runtime["total"] = settings.getTotalRuntime();

    JsonObject scope = doc["scope"].to<JsonObject>();
    scope["a"] = waveform.getSample(0);
    scope["b"] = waveform.getSample(1);

    JsonObject system = doc["system"].to<JsonObject>();
    populateSystemMetrics(system);
    JsonObject waveformJson = system["waveform"].to<JsonObject>();
    uint32_t now = millis();
    uint32_t lastFillMs = waveform.getLastBufferFillMs();
    waveformJson["lastBufferFillMs"] = lastFillMs;
    waveformJson["bufferFillAgeMs"] = lastFillMs == 0 ? 0 : now - lastFillMs;
    waveformJson["bufferFillCount"] = waveform.getBufferFillCount();
    waveformJson["dmaRunning"] = waveform.isDmaRunning();

    JsonObject amp = doc["amp"].to<JsonObject>();
#if AMP_MONITOR_ENABLE
    amp["enabled"] = true;
    amp["temperatureC"] = ampMonitor.getTemperatureC();
    amp["thermalOk"] = ampMonitor.isThermalOk();
    amp["state"] = ampMonitor.isThermalOk() ? "OK" : "TRIPPED";
    amp["warnC"] = settings.get().ampTempWarnC;
    amp["shutdownC"] = settings.get().ampTempShutdownC;
#else
    amp["enabled"] = false;
#endif

    const NetworkConfig& cfg = networkManager.getConfig();
    char ip[18] = "";
    String stationSsid;
    const char* ssid = cfg.ssid;
    if (networkManager.isConnected()) {
        formatIpAddress(WiFi.localIP(), ip, sizeof(ip));
        stationSsid = WiFi.SSID();
        ssid = stationSsid.c_str();
    } else if (networkManager.isApActive()) {
        formatIpAddress(WiFi.softAPIP(), ip, sizeof(ip));
        ssid = cfg.apSsid;
    }

    JsonObject net = doc["network"].to<JsonObject>();
    net["available"] = networkManager.isAvailable();
    net["enabled"] = networkManager.isEnabled();
    net["status"] = networkManager.statusText();
    net["ip"] = ip;
    net["ssid"] = ssid;
    net["rssi"] = networkManager.rssi();
    net["clients"] = networkManager.connectedClientCount();
    net["standbyMode"] = cfg.standbyMode;
    net["ecoStandbySuspended"] = networkManager.isEcoStandbySuspended();

    JsonObject auth = doc["auth"].to<JsonObject>();
    net["hiddenSsid"] = cfg.hiddenSsid;
    auth["readOnlyMode"] = cfg.readOnlyMode;
    auth["deviceLockEnabled"] = cfg.deviceLockEnabled;
    auth["deviceLocked"] = networkManager.isDeviceLocked();
    auth["required"] = networkManager.isWebAccessLocked();
    auth["unlocked"] = hasWriteAccess();
}

void WebInterface::streamStatus(Print& out) {
    // High-frequency status path. It avoids JsonDocument allocation and writes a complete JSON object directly to the response stream.
    const NetworkConfig& cfg = networkManager.getConfig();
    char ip[18] = "";
    String stationSsid;
    const char* ssid = cfg.ssid;
    if (networkManager.isConnected()) {
        formatIpAddress(WiFi.localIP(), ip, sizeof(ip));
        stationSsid = WiFi.SSID();
        ssid = stationSsid.c_str();
    } else if (networkManager.isApActive()) {
        formatIpAddress(WiFi.softAPIP(), ip, sizeof(ip));
        ssid = cfg.apSsid;
    }

    out.write('{');
    bool first = true;
    writeStringProp(out, first, "firmware", FIRMWARE_VERSION);
    writeStringProp(out, first, "buildDate", BUILD_DATE);
    writeBoolProp(out, first, "safeMode", safeModeActive);
    writeUIntProp(out, first, "sessionId", errorHandler.getSessionId());

    beginObjectProp(out, first, "motor");
    bool objectFirst = true;
    writeStringProp(out, objectFirst, "state", motorStateName());
    writeIntProp(out, objectFirst, "stateCode", (long)motor.getState());
    writeBoolProp(out, objectFirst, "running", motor.isRunning());
    writeBoolProp(out, objectFirst, "standby", motor.isStandby());
    writeIntProp(out, objectFirst, "speed", (long)motor.getSpeed());
    writeStringProp(out, objectFirst, "speedName", speedName(motor.getSpeed()));
    writeFloatProp(out, objectFirst, "frequency", motor.getCurrentFrequency());
    writeFloatProp(out, objectFirst, "pitch", motor.getPitchPercent());
    writeFloatProp(out, objectFirst, "pitchRange", motor.getPitchRange());
    writeFloatProp(out, objectFirst, "motionProgress", motor.getMotionProgress());
    writeBoolProp(out, objectFirst, "speedRamping", motor.isSpeedRamping());
    writeBoolProp(out, objectFirst, "relayTest", motor.isRelayTestMode());
    writeBoolProp(out, objectFirst, "outputInterlocked", errorHandler.hasCriticalError());
    writeStringProp(out, objectFirst, "outputBackend", powerStage.backendName());
    writeBoolProp(out, objectFirst, "driverEnabled", powerStage.isEnabled());
    writeBoolProp(out, objectFirst, "driverEnablePending", powerStage.isEnablePending());
    writeBoolProp(out, objectFirst, "driverFault", powerStage.hasFault());
    beginObjectProp(out, objectFirst, "output");
    bool outputFirst = true;
    writeStringProp(out, outputFirst, "state", powerStage.stateName());
    writeIntProp(out, outputFirst, "stateCode", (long)powerStage.state());
    PowerStageMetrics stageMetrics = powerStage.metrics();
    beginObjectProp(out, outputFirst, "metrics");
    bool stageMetricsFirst = true;
    writeUIntProp(out, stageMetricsFirst, "enableAttempts", stageMetrics.enableAttempts);
    writeUIntProp(out, stageMetricsFirst, "successfulEnables", stageMetrics.successfulEnables);
    writeUIntProp(out, stageMetricsFirst, "faultCount", stageMetrics.faultCount);
    writeUIntProp(out, stageMetricsFirst, "wakeFaultCount", stageMetrics.wakeFaultCount);
    writeUIntProp(out, stageMetricsFirst, "runningFaultCount", stageMetrics.runningFaultCount);
    out.write('}');
    beginArrayProp(out, outputFirst, "channels");
    bool channelFirst = true;
    SpeedSettings& outputSpeed = settings.getCurrentSpeedSettings();
    for (uint8_t channel = 0; channel < 4; channel++) {
        writeComma(out, channelFirst);
        out.write('{');
        bool valueFirst = true;
        writeFloatProp(out, valueFirst, "targetPhase", outputSpeed.phaseOffset[channel]);
        writeFloatProp(out, valueFirst, "appliedPhase", waveform.getAppliedPhaseDegrees(channel));
        writeIntProp(out, valueFirst, "targetGain", outputSpeed.channelAmplitude[channel]);
        writeFloatProp(out, valueFirst, "appliedGain", waveform.getAppliedChannelGainPercent(channel));
        writeFloatProp(out, valueFirst, "headroom", waveform.getModulationHeadroomPercent(channel));
        writeUIntProp(out, valueFirst, "clippingCount", waveform.getClippingCount(channel));
        out.write('}');
    }
    out.write(']');
    PowerStageFaultSnapshot faultSnapshot = powerStage.faultSnapshot();
    beginObjectProp(out, outputFirst, "lastFault");
    bool faultFirst = true;
    writeBoolProp(out, faultFirst, "valid", faultSnapshot.valid);
    if (faultSnapshot.valid) {
        writeUIntProp(out, faultFirst, "timestampMs", faultSnapshot.timestampMs);
        writeIntProp(out, faultFirst, "originState", faultSnapshot.originState);
        writeIntProp(out, faultFirst, "motorState", faultSnapshot.motorState);
        writeIntProp(out, faultFirst, "speed", faultSnapshot.speed);
        writeFloatProp(out, faultFirst, "frequencyHz", faultSnapshot.frequencyHz);
        writeUIntProp(out, faultFirst, "bufferFillCount", faultSnapshot.bufferFillCount);
        beginArrayProp(out, faultFirst, "clippingCount");
        for (uint8_t channel = 0; channel < 4; channel++) { if (channel) out.write(','); out.print(faultSnapshot.clippingCount[channel]); }
        out.write(']');
        beginArrayProp(out, faultFirst, "phaseOffset");
        for (uint8_t channel = 0; channel < 4; channel++) { if (channel) out.write(','); out.print(faultSnapshot.phaseOffset[channel], 3); }
        out.write(']');
        beginArrayProp(out, faultFirst, "channelGain");
        for (uint8_t channel = 0; channel < 4; channel++) { if (channel) out.write(','); out.print(faultSnapshot.channelGain[channel]); }
        out.write(']');
    }
    out.write('}');
    out.write('}');
    writeIntProp(out, objectFirst, "criticalCode", (long)errorHandler.getCriticalCode());
    writeStringProp(out, objectFirst, "criticalMessage", errorHandler.getCriticalMessage());
    writeIntProp(out, objectFirst, "relayStage", motor.getRelayTestStage());
    writeIntProp(out, objectFirst, "relayStageCount", motor.getRelayTestStageCount());
#if CLOSED_LOOP_SPEED_ENABLE
    SpeedFeedbackStatus feedback = speedFeedback.getStatus();
    SpeedFeedbackSetupStatus setup = speedFeedback.getSetupStatus();
    beginObjectProp(out, objectFirst, "closedLoop");
    bool nestedFirst = true;
    writeBoolProp(out, nestedFirst, "compiled", true);
    writeBoolProp(out, nestedFirst, "enabled", settings.get().closedLoopEnabled);
    writeIntProp(out, nestedFirst, "controlMode", settings.get().closedLoopControlMode);
    writeIntProp(out, nestedFirst, "sensorMode", settings.get().closedLoopSensorMode);
    writeBoolProp(out, nestedFirst, "active", motor.isClosedLoopActive());
    writeBoolProp(out, nestedFirst, "saturated", motor.isClosedLoopSaturated());
    writeBoolProp(out, nestedFirst, "ampRecoveryActive", motor.isClosedLoopAmpRecoveryActive());
    writeFloatProp(out, nestedFirst, "targetRpm", motor.getClosedLoopTargetRpm());
    writeFloatProp(out, nestedFirst, "requestedTargetRpm", motor.getClosedLoopRequestedTargetRpm());
    writeFloatProp(out, nestedFirst, "rampTargetRpm", motor.getClosedLoopRampTargetRpm());
    writeFloatProp(out, nestedFirst, "referenceTargetRpm", motor.getClosedLoopReferenceTargetRpm());
    writeFloatProp(out, nestedFirst, "pitchOffsetRpm", motor.getClosedLoopPitchOffsetRpm());
    writeIntProp(out, nestedFirst, "pitchTargetMode", settings.get().closedLoopPitchTargetMode);
    writeFloatProp(out, nestedFirst, "measuredRpm", feedback.measuredRpm);
    writeFloatProp(out, nestedFirst, "filteredRpm", feedback.filteredRpm);
    writeFloatProp(out, nestedFirst, "rpmError", feedback.rpmError);
    writeFloatProp(out, nestedFirst, "correctionHz", motor.getClosedLoopCorrectionHz());
    writeBoolProp(out, nestedFirst, "signalValid", feedback.signalValid);
    writeBoolProp(out, nestedFirst, "locked", feedback.locked);
    writeIntProp(out, nestedFirst, "direction", feedback.direction);
    writeIntProp(out, nestedFirst, "rawDirection", feedback.rawDirection);
    writeBoolProp(out, nestedFirst, "pinAHigh", feedback.pinAHigh);
    writeBoolProp(out, nestedFirst, "pinBHigh", feedback.pinBHigh);
    writeIntProp(out, nestedFirst, "count", feedback.count);
    writeIntProp(out, nestedFirst, "countDelta", feedback.countDelta);
    writeUIntProp(out, nestedFirst, "invalidTransitions", feedback.invalidTransitions);
    writeUIntProp(out, nestedFirst, "debouncedTransitions", feedback.debouncedTransitions);
    writeUIntProp(out, nestedFirst, "lastPulseAgeMs", feedback.lastPulseAgeMs);
    beginObjectProp(out, nestedFirst, "health");
    bool healthFirst = true;
    writeUIntProp(out, healthFirst, "acceptedTransitions", feedback.acceptedTransitions);
    writeUIntProp(out, healthFirst, "totalTransitions", feedback.totalTransitions);
    writeUIntProp(out, healthFirst, "invalidTransitions", feedback.invalidTransitions);
    writeUIntProp(out, healthFirst, "debouncedTransitions", feedback.debouncedTransitions);
    writeFloatProp(out, healthFirst, "invalidTransitionPercent", feedback.invalidTransitionPercent);
    writeFloatProp(out, healthFirst, "debouncedTransitionPercent", feedback.debouncedTransitionPercent);
    writeUIntProp(out, healthFirst, "intervalSamples", feedback.intervalSamples);
    writeUIntProp(out, healthFirst, "lastIntervalUs", feedback.lastIntervalUs);
    writeUIntProp(out, healthFirst, "minIntervalUs", feedback.minIntervalUs);
    writeUIntProp(out, healthFirst, "maxIntervalUs", feedback.maxIntervalUs);
    writeUIntProp(out, healthFirst, "averageIntervalUs", feedback.averageIntervalUs);
    writeUIntProp(out, healthFirst, "averageJitterUs", feedback.averageJitterUs);
    writeFloatProp(out, healthFirst, "averageJitterPercent", feedback.averageJitterPercent);
    out.write('}');
    beginObjectProp(out, nestedFirst, "setup");
    bool setupFirst = true;
    writeBoolProp(out, setupFirst, "active", setup.active);
    writeBoolProp(out, setupFirst, "pinAHigh", setup.pinAHigh);
    writeBoolProp(out, setupFirst, "pinBHigh", setup.pinBHigh);
    writeUIntProp(out, setupFirst, "elapsedMs", setup.elapsedMs);
    writeIntProp(out, setupFirst, "countDelta", setup.countDelta);
    writeUIntProp(out, setupFirst, "invalidDelta", setup.invalidDelta);
    writeUIntProp(out, setupFirst, "debouncedDelta", setup.debouncedDelta);
    writeIntProp(out, setupFirst, "rawDirection", setup.rawDirection);
    writeIntProp(out, setupFirst, "correctedDirection", setup.correctedDirection);
    writeUIntProp(out, setupFirst, "suggestedCountsPerRev", setup.suggestedCountsPerRev);
    writeBoolProp(out, setupFirst, "suggestedReverseDirection", setup.suggestedReverseDirection);
    out.write('}');

    ClosedLoopTuningStatus tuning = motor.getClosedLoopTuningStatus();
    ClosedLoopMetrics metrics = tuning.metrics;
    beginObjectProp(out, nestedFirst, "metrics");
    bool metricsFirst = true;
    writeUIntProp(out, metricsFirst, "sampleCount", metrics.sampleCount);
    writeUIntProp(out, metricsFirst, "validSamples", metrics.validSamples);
    writeUIntProp(out, metricsFirst, "lockedSamples", metrics.lockedSamples);
    writeUIntProp(out, metricsFirst, "validMs", metrics.validMs);
    writeUIntProp(out, metricsFirst, "lockedMs", metrics.lockedMs);
    writeUIntProp(out, metricsFirst, "saturatedMs", metrics.saturatedMs);
    writeUIntProp(out, metricsFirst, "dropoutEvents", metrics.dropoutEvents);
    writeUIntProp(out, metricsFirst, "saturationEvents", metrics.saturationEvents);
    writeUIntProp(out, metricsFirst, "directionFaultEvents", metrics.directionFaultEvents);
    writeUIntProp(out, metricsFirst, "plausibilityEvents", metrics.plausibilityEvents);
    writeUIntProp(out, metricsFirst, "lockTimeoutEvents", metrics.lockTimeoutEvents);
    writeUIntProp(out, metricsFirst, "ampRecoveryEvents", metrics.ampRecoveryEvents);
    writeUIntProp(out, metricsFirst, "errorSignChanges", metrics.errorSignChanges);
    writeFloatProp(out, metricsFirst, "averageErrorRpm", metrics.averageErrorRpm);
    writeFloatProp(out, metricsFirst, "averageAbsErrorRpm", metrics.averageAbsErrorRpm);
    writeFloatProp(out, metricsFirst, "peakAbsErrorRpm", metrics.peakAbsErrorRpm);
    writeFloatProp(out, metricsFirst, "lastErrorRpm", metrics.lastErrorRpm);
    writeFloatProp(out, metricsFirst, "averageCorrectionHz", metrics.averageCorrectionHz);
    out.write('}');

    beginObjectProp(out, nestedFirst, "tuning");
    bool tuneFirst = true;
    writeBoolProp(out, tuneFirst, "active", tuning.active);
    writeIntProp(out, tuneFirst, "step", tuning.step);
    writeStringProp(out, tuneFirst, "stepName", tuning.stepName);
    writeStringProp(out, tuneFirst, "instruction", tuning.instruction);
    writeStringProp(out, tuneFirst, "recommendation", tuning.recommendation);
    writeIntProp(out, tuneFirst, "recommendationAction", tuning.recommendationAction);
    writeBoolProp(out, tuneFirst, "canApplyRecommendation", tuning.canApplyRecommendation);
    out.write('}');

    beginArrayProp(out, nestedFirst, "trend");
    bool trendFirst = true;
    uint8_t trendCount = motor.getClosedLoopTrendCount();
    for (uint8_t i = 0; i < trendCount; i++) {
        ClosedLoopTrendPoint point;
        if (!motor.getClosedLoopTrendPoint(i, point)) continue;
        writeComma(out, trendFirst);
        out.write('{');
        bool pointFirst = true;
        writeUIntProp(out, pointFirst, "sampleTimeMs", point.sampleTimeMs);
        writeFloatProp(out, pointFirst, "targetRpm", point.targetRpm);
        writeFloatProp(out, pointFirst, "measuredRpm", point.measuredRpm);
        writeFloatProp(out, pointFirst, "errorRpm", point.errorRpm);
        writeFloatProp(out, pointFirst, "correctionHz", point.correctionHz);
        writeBoolProp(out, pointFirst, "signalValid", point.signalValid);
        writeBoolProp(out, pointFirst, "locked", point.locked);
        out.write('}');
    }
    out.write(']');
    out.write('}');
#else
    beginObjectProp(out, objectFirst, "closedLoop");
    bool nestedFirst = true;
    writeBoolProp(out, nestedFirst, "compiled", false);
    out.write('}');
#endif
    out.write('}');

    beginObjectProp(out, first, "runtime");
    objectFirst = true;
    writeUIntProp(out, objectFirst, "session", settings.getSessionRuntime());
    writeUIntProp(out, objectFirst, "total", settings.getTotalRuntime());
    out.write('}');

    beginObjectProp(out, first, "scope");
    objectFirst = true;
    writeIntProp(out, objectFirst, "a", waveform.getSample(0));
    writeIntProp(out, objectFirst, "b", waveform.getSample(1));
    out.write('}');

    streamSystemMetrics(out, first);

    beginObjectProp(out, first, "amp");
    objectFirst = true;
#if AMP_MONITOR_ENABLE
    writeBoolProp(out, objectFirst, "enabled", true);
    writeFloatProp(out, objectFirst, "temperatureC", ampMonitor.getTemperatureC());
    writeBoolProp(out, objectFirst, "thermalOk", ampMonitor.isThermalOk());
    writeStringProp(out, objectFirst, "state", ampMonitor.isThermalOk() ? "OK" : "TRIPPED");
    writeFloatProp(out, objectFirst, "warnC", settings.get().ampTempWarnC);
    writeFloatProp(out, objectFirst, "shutdownC", settings.get().ampTempShutdownC);
#else
    writeBoolProp(out, objectFirst, "enabled", false);
#endif
    out.write('}');

    beginObjectProp(out, first, "network");
    objectFirst = true;
    writeBoolProp(out, objectFirst, "available", networkManager.isAvailable());
    writeBoolProp(out, objectFirst, "enabled", networkManager.isEnabled());
    writeStringProp(out, objectFirst, "status", networkManager.statusText());
    writeStringProp(out, objectFirst, "ip", ip);
    writeStringProp(out, objectFirst, "ssid", ssid);
    writeIntProp(out, objectFirst, "rssi", networkManager.rssi());
    writeIntProp(out, objectFirst, "clients", networkManager.connectedClientCount());
    writeBoolProp(out, objectFirst, "hiddenSsid", cfg.hiddenSsid);
    writeIntProp(out, objectFirst, "standbyMode", cfg.standbyMode);
    writeBoolProp(out, objectFirst, "ecoStandbySuspended", networkManager.isEcoStandbySuspended());
    out.write('}');

    beginObjectProp(out, first, "auth");
    objectFirst = true;
    writeBoolProp(out, objectFirst, "readOnlyMode", cfg.readOnlyMode);
    writeBoolProp(out, objectFirst, "deviceLockEnabled", cfg.deviceLockEnabled);
    writeBoolProp(out, objectFirst, "deviceLocked", networkManager.isDeviceLocked());
    writeBoolProp(out, objectFirst, "required", networkManager.isWebAccessLocked());
    writeBoolProp(out, objectFirst, "unlocked", hasWriteAccess());
    out.write('}');

    out.write('}');
}

void WebInterface::handleStatus() {
    if (rejectOpenSetupAccess()) return;

    // Prefer chunked streaming to keep status allocation-free. Fall back to a JsonDocument response for clients/servers that reject chunked mode.
    addCommonSecurityHeaders();
    _server.sendHeader("Cache-Control", "no-store");
    if (_server.chunkedResponseModeStart(200, PSTR("application/json"))) {
        ServerBufferedPrint out(_server);
        streamStatus(out);
        out.flush();
        _server.chunkedResponseFinalize();
        return;
    }

    JsonDocument doc;
    populateStatus(doc);
    sendJson(200, doc);
}

void WebInterface::handleEventsGet() {
    if (rejectOpenSetupAccess()) return;

    // A lightweight one-shot Server-Sent Event response. The browser reconnects and gets a fresh status event rather than holding a long-lived connection.
    addCommonSecurityHeaders();
    _server.sendHeader("Cache-Control", "no-store");
    if (_server.chunkedResponseModeStart(200, PSTR("text/event-stream"))) {
        _server.sendContent_P(PSTR("retry: 1000\n"));
        _server.sendContent_P(PSTR("event: status\n"));
        _server.sendContent_P(PSTR("data: "));
        ServerBufferedPrint out(_server);
        streamStatus(out);
        out.flush();
        _server.sendContent_P(PSTR("\n\n"));
        _server.chunkedResponseFinalize();
        return;
    }

    JsonDocument doc;
    populateStatus(doc);
    const size_t prefixLength = 32;
    _server.setContentLength(prefixLength + measureJson(doc) + 2);
    _server.send(200, "text/event-stream", "", 0);
    _server.sendContent_P(PSTR("retry: 1000\nevent: status\ndata: "));
    ServerBufferedPrint out(_server);
    serializeJson(doc, out);
    out.flush();
    _server.sendContent_P(PSTR("\n\n"));
}

void WebInterface::handleSettingsGet() {
    if (rejectOpenSetupAccess()) return;

    // Settings GET mirrors the browser schema names exactly so the front-end can render and diff without another mapping table.
    JsonDocument doc;
    GlobalSettings& g = settings.get();
    JsonObject global = doc["global"].to<JsonObject>();

    global["schemaVersion"] = g.schemaVersion;
    global["phaseMode"] = g.phaseMode;
    global["motorTopology"] = g.motorTopology;
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
    global["activeBrakingAllowed"] = g.activeBrakingAllowed;
#endif
    global["phaseSlewDegreesPerSecond"] = g.phaseSlewDegreesPerSecond;
    global["gainSlewPercentPerSecond"] = g.gainSlewPercentPerSecond;
    global["maxAmplitude"] = g.maxAmplitude;
    global["softStartCurve"] = g.softStartCurve;
    global["smoothSwitching"] = g.smoothSwitching;
    global["switchRampDuration"] = g.switchRampDuration;
    global["brakeMode"] = g.brakeMode;
    global["brakeDuration"] = g.brakeDuration;
    global["brakePulseGap"] = g.brakePulseGap;
    global["brakeStartFreq"] = g.brakeStartFreq;
    global["brakeStopFreq"] = g.brakeStopFreq;
    global["softStopCutoff"] = g.softStopCutoff;
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
    global["relayActiveHigh"] = g.relayActiveHigh;
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS && ENABLE_STANDBY
    global["muteRelayLinkStandby"] = g.muteRelayLinkStandby;
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
    global["muteRelayLinkStartStop"] = g.muteRelayLinkStartStop;
    global["powerOnRelayDelay"] = g.powerOnRelayDelay;
#endif
    global["displayBrightness"] = g.displayBrightness;
    global["displaySleepDelay"] = g.displaySleepDelay;
    global["screensaverEnabled"] = g.screensaverEnabled;
    global["autoDimDelay"] = g.autoDimDelay;
    global["showRuntime"] = g.showRuntime;
    global["showCpuDashboard"] = g.showCpuDashboard;
    global["showMemoryDashboard"] = g.showMemoryDashboard;
    global["showFlashDashboard"] = g.showFlashDashboard;
    global["errorDisplayEnabled"] = g.errorDisplayEnabled;
    global["errorDisplayDuration"] = g.errorDisplayDuration;
#if ENABLE_STANDBY
    global["autoStandbyDelay"] = g.autoStandbyDelay;
#endif
    global["autoStart"] = g.autoStart;
#if ENABLE_STANDBY
    global["autoBoot"] = g.autoBoot;
#endif
    global["pitchResetOnStop"] = g.pitchResetOnStop;
    global["reverseEncoder"] = g.reverseEncoder;
    global["pitchStepSize"] = g.pitchStepSize;
    global["rampType"] = g.rampType;
    global["screensaverMode"] = g.screensaverMode;
    global["enable78rpm"] = g.enable78rpm;
    global["vfBlend"] = g.vfBlend;
    global["vfLowFreq"] = g.vfLowFreq;
    global["vfLowLevel"] = g.vfLowLevel;
    global["vfMidFreq"] = g.vfMidFreq;
    global["vfMidLevel"] = g.vfMidLevel;
    global["vfBaseFreq"] = g.vfBaseFreq;
#if CLOSED_LOOP_SPEED_ENABLE
    global["closedLoopEnabled"] = g.closedLoopEnabled;
    global["closedLoopControlMode"] = g.closedLoopControlMode;
    global["closedLoopSensorMode"] = g.closedLoopSensorMode;
    global["closedLoopTargetRpm33"] = g.closedLoopTargetRpm[SPEED_33];
    global["closedLoopTargetRpm45"] = g.closedLoopTargetRpm[SPEED_45];
    global["closedLoopTargetRpm78"] = g.closedLoopTargetRpm[SPEED_78];
    global["closedLoopCountsPerRev"] = g.closedLoopCountsPerRev;
    global["closedLoopPulseEdge"] = g.closedLoopPulseEdge;
    global["closedLoopQuadratureMode"] = g.closedLoopQuadratureMode;
    global["closedLoopReverseDirection"] = g.closedLoopReverseDirection;
    global["closedLoopDirectionFaultAction"] = g.closedLoopDirectionFaultAction;
    global["closedLoopDebounceUs"] = g.closedLoopDebounceUs;
    global["closedLoopTimeoutMs"] = g.closedLoopTimeoutMs;
    global["closedLoopEngageDelayMs"] = g.closedLoopEngageDelayMs;
    global["closedLoopUpdateIntervalMs"] = g.closedLoopUpdateIntervalMs;
    global["closedLoopFilterAlpha"] = g.closedLoopFilterAlpha;
    global["closedLoopDropoutAction"] = g.closedLoopDropoutAction;
    global["closedLoopRequireSignalBeforeEngage"] = g.closedLoopRequireSignalBeforeEngage;
    global["closedLoopRequireNearTargetBeforeEngage"] = g.closedLoopRequireNearTargetBeforeEngage;
    global["closedLoopEngageToleranceRpm"] = g.closedLoopEngageToleranceRpm;
    global["closedLoopRampMode"] = g.closedLoopRampMode;
    global["closedLoopPitchSlewRpmPerSec"] = g.closedLoopPitchSlewRpmPerSec;
    global["closedLoopPitchResetThresholdRpm"] = g.closedLoopPitchResetThresholdRpm;
    global["closedLoopPitchTargetMode"] = g.closedLoopPitchTargetMode;
    global["closedLoopSaturationTimeMs"] = g.closedLoopSaturationTimeMs;
    global["closedLoopSaturationAction"] = g.closedLoopSaturationAction;
    global["closedLoopPlausibilityMinRpm"] = g.closedLoopPlausibilityMinRpm;
    global["closedLoopPlausibilityMaxRpm"] = g.closedLoopPlausibilityMaxRpm;
    global["closedLoopPlausibilityAction"] = g.closedLoopPlausibilityAction;
    global["closedLoopLockTimeoutMs"] = g.closedLoopLockTimeoutMs;
    global["closedLoopLockTimeoutAction"] = g.closedLoopLockTimeoutAction;
    global["closedLoopAmpRecoveryMode"] = g.closedLoopAmpRecoveryMode;
    global["closedLoopAmpRecoveryDelayMs"] = g.closedLoopAmpRecoveryDelayMs;
#endif
    global["bootSpeed"] = g.bootSpeed;
#if AMP_MONITOR_ENABLE
    global["ampTempWarnC"] = g.ampTempWarnC;
    global["ampTempShutdownC"] = g.ampTempShutdownC;
#endif
    global["totalRuntime"] = g.totalRuntime;

    JsonArray speeds = doc["speeds"].to<JsonArray>();
    for (int i = 0; i < 3; i++) {
        SpeedSettings& s = g.speeds[i];
        JsonObject speed = speeds.add<JsonObject>();
        speed["frequency"] = s.frequency;
        speed["minFrequency"] = s.minFrequency;
        speed["maxFrequency"] = s.maxFrequency;
        JsonArray phase = speed["phaseOffset"].to<JsonArray>();
        for (int p = 0; p < 4; p++) phase.add(s.phaseOffset[p]);
        JsonArray gains = speed["channelAmplitude"].to<JsonArray>();
        for (int p = 0; p < 4; p++) gains.add(s.channelAmplitude[p]);
        speed["softStartDuration"] = s.softStartDuration;
        speed["reducedAmplitude"] = s.reducedAmplitude;
        speed["amplitudeDelay"] = s.amplitudeDelay;
        speed["startupKick"] = s.startupKick;
        speed["startupKickDuration"] = s.startupKickDuration;
        speed["startupKickRampDuration"] = s.startupKickRampDuration;
        speed["filterType"] = s.filterType;
        speed["iirAlpha"] = s.iirAlpha;
        speed["firProfile"] = s.firProfile;
#if CLOSED_LOOP_SPEED_ENABLE
        ClosedLoopSpeedTuning& t = g.closedLoopTuning[i];
        speed["closedLoopDeadbandRpm"] = t.deadbandRpm;
        speed["closedLoopLockToleranceRpm"] = t.lockToleranceRpm;
        speed["closedLoopLockTimeMs"] = t.lockTimeMs;
        speed["closedLoopKp"] = t.kp;
        speed["closedLoopKi"] = t.ki;
        speed["closedLoopKd"] = t.kd;
        speed["closedLoopIntegralLimitHz"] = t.integralLimitHz;
        speed["closedLoopCorrectionLimitHz"] = t.correctionLimitHz;
        speed["closedLoopSlewLimitHzPerSec"] = t.slewLimitHzPerSec;
        speed["closedLoopRampKp"] = t.rampKp;
        speed["closedLoopRampCorrectionLimitHz"] = t.rampCorrectionLimitHz;
#endif
    }

    sendJson(200, doc);
}

void WebInterface::handleSettingsPost() {
    if (rejectOpenSetupAccess()) return;
    if (requireWriteAccess()) return;
    if (motor.getState() == STATE_STOPPING) {
        sendError(409, "Settings changes are blocked until braking completes");
        return;
    }

    JsonDocument doc;
    if (!parseBody(doc)) return;

    // Apply only provided fields, clamp each value, then run full normalization before applying motor/waveform settings.
    GlobalSettings& g = settings.get();
    GlobalSettings previous = g;
    beginJsonMutation();
    if (!doc["global"].isNull() && !doc["global"].is<JsonObject>()) {
        rejectJsonValue("global", "an object");
    }
    if (!doc["speeds"].isNull() && !doc["speeds"].is<JsonArray>()) {
        rejectJsonValue("speeds", "an array");
    }
    if (!doc["save"].isNull() && !doc["save"].is<bool>()) {
        rejectJsonValue("save", "a boolean");
    }
    JsonObject global = doc["global"].as<JsonObject>();
    if (!global.isNull()) {
        setByte(global, "phaseMode", g.phaseMode, 1, MAX_PHASE_MODE);
        setByte(global, "motorTopology", g.motorTopology, MOTOR_TOPOLOGY_CUSTOM, MOTOR_TOPOLOGY_THREE_PHASE);
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
        setBool(global, "activeBrakingAllowed", g.activeBrakingAllowed);
#endif
        setFloat(global, "phaseSlewDegreesPerSecond", g.phaseSlewDegreesPerSecond, 0.0f, 3600.0f);
        setFloat(global, "gainSlewPercentPerSecond", g.gainSlewPercentPerSecond, 0.0f, 1000.0f);
        setByte(global, "maxAmplitude", g.maxAmplitude, 0, 100);
        setByte(global, "softStartCurve", g.softStartCurve, 0, 2);
        setBool(global, "smoothSwitching", g.smoothSwitching);
        setByte(global, "switchRampDuration", g.switchRampDuration, 1, 5);
        setByte(global, "brakeMode", g.brakeMode, 0, BRAKE_SOFT_STOP);
        setFloat(global, "brakeDuration", g.brakeDuration, 0.0f, 10.0f);
        setFloat(global, "brakePulseGap", g.brakePulseGap, 0.1f, 2.0f);
        setFloat(global, "brakeStartFreq", g.brakeStartFreq, 10.0f, 200.0f);
        setFloat(global, "brakeStopFreq", g.brakeStopFreq, 0.0f, 50.0f);
        setFloat(global, "softStopCutoff", g.softStopCutoff, 0.0f, 50.0f);
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && (ENABLE_STANDBY || ENABLE_MUTE_RELAYS)
        setBool(global, "relayActiveHigh", g.relayActiveHigh);
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS && ENABLE_STANDBY
        setBool(global, "muteRelayLinkStandby", g.muteRelayLinkStandby);
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM && ENABLE_MUTE_RELAYS
        setBool(global, "muteRelayLinkStartStop", g.muteRelayLinkStartStop);
        setByte(global, "powerOnRelayDelay", g.powerOnRelayDelay, 0, 10);
#endif
        setByte(global, "displayBrightness", g.displayBrightness, 0, 255);
        setByte(global, "displaySleepDelay", g.displaySleepDelay, 0, 6);
        setBool(global, "screensaverEnabled", g.screensaverEnabled);
        setByte(global, "autoDimDelay", g.autoDimDelay, 0, 60);
        setBool(global, "showRuntime", g.showRuntime);
        setBool(global, "showCpuDashboard", g.showCpuDashboard);
        setBool(global, "showMemoryDashboard", g.showMemoryDashboard);
        setBool(global, "showFlashDashboard", g.showFlashDashboard);
        setBool(global, "errorDisplayEnabled", g.errorDisplayEnabled);
        setByte(global, "errorDisplayDuration", g.errorDisplayDuration, 1, 60);
#if ENABLE_STANDBY
        setByte(global, "autoStandbyDelay", g.autoStandbyDelay, 0, 60);
#endif
        setBool(global, "autoStart", g.autoStart);
#if ENABLE_STANDBY
        setBool(global, "autoBoot", g.autoBoot);
#endif
        setBool(global, "pitchResetOnStop", g.pitchResetOnStop);
        setBool(global, "reverseEncoder", g.reverseEncoder);
        setFloat(global, "pitchStepSize", g.pitchStepSize, 0.01f, 1.0f);
        setByte(global, "rampType", g.rampType, RAMP_LINEAR, RAMP_SCURVE);
        setByte(global, "screensaverMode", g.screensaverMode, SAVER_BOUNCE, SAVER_LISSAJOUS);
        setBool(global, "enable78rpm", g.enable78rpm);
        setByte(global, "vfBlend", g.vfBlend, 0, 100);
        setFloat(global, "vfLowFreq", g.vfLowFreq, 0.0f, 50.0f);
        setByte(global, "vfLowLevel", g.vfLowLevel, 0, 100);
        setFloat(global, "vfMidFreq", g.vfMidFreq, 0.0f, 100.0f);
        setByte(global, "vfMidLevel", g.vfMidLevel, 0, 100);
        setFloat(global, "vfBaseFreq", g.vfBaseFreq, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ);
#if CLOSED_LOOP_SPEED_ENABLE
        setBool(global, "closedLoopEnabled", g.closedLoopEnabled);
        setByte(global, "closedLoopControlMode", g.closedLoopControlMode, CLOSED_LOOP_CONTROL_MONITOR, CLOSED_LOOP_CONTROL_CORRECT);
        setByte(global, "closedLoopSensorMode", g.closedLoopSensorMode, CLOSED_LOOP_SENSOR_PULSE, CLOSED_LOOP_SENSOR_QUADRATURE);
        setFloat(global, "closedLoopTargetRpm33", g.closedLoopTargetRpm[SPEED_33], 1.0f, 120.0f);
        setFloat(global, "closedLoopTargetRpm45", g.closedLoopTargetRpm[SPEED_45], 1.0f, 120.0f);
        setFloat(global, "closedLoopTargetRpm78", g.closedLoopTargetRpm[SPEED_78], 1.0f, 120.0f);
        setUInt16(global, "closedLoopCountsPerRev", g.closedLoopCountsPerRev, 1, 20000);
        setByte(global, "closedLoopPulseEdge", g.closedLoopPulseEdge, CLOSED_LOOP_EDGE_RISING, CLOSED_LOOP_EDGE_CHANGE);
        setByte(global, "closedLoopQuadratureMode", g.closedLoopQuadratureMode, CLOSED_LOOP_QUAD_X1, CLOSED_LOOP_QUAD_X4);
        setBool(global, "closedLoopReverseDirection", g.closedLoopReverseDirection);
        setByte(global, "closedLoopDirectionFaultAction", g.closedLoopDirectionFaultAction, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP);
        setUInt16(global, "closedLoopDebounceUs", g.closedLoopDebounceUs, 0, 50000);
        setUInt16(global, "closedLoopTimeoutMs", g.closedLoopTimeoutMs, 100, 10000);
        setUInt16(global, "closedLoopEngageDelayMs", g.closedLoopEngageDelayMs, 0, 30000);
        setUInt16(global, "closedLoopUpdateIntervalMs", g.closedLoopUpdateIntervalMs, 20, 1000);
        setFloat(global, "closedLoopFilterAlpha", g.closedLoopFilterAlpha, 0.01f, 1.0f);
        setFloat(global, "closedLoopDeadbandRpm", g.closedLoopDeadbandRpm, 0.0f, 5.0f);
        setFloat(global, "closedLoopLockToleranceRpm", g.closedLoopLockToleranceRpm, 0.01f, 5.0f);
        setUInt16(global, "closedLoopLockTimeMs", g.closedLoopLockTimeMs, 0, 30000);
        setFloat(global, "closedLoopKp", g.closedLoopKp, 0.0f, 20.0f);
        setFloat(global, "closedLoopKi", g.closedLoopKi, 0.0f, 20.0f);
        setFloat(global, "closedLoopKd", g.closedLoopKd, 0.0f, 20.0f);
        setFloat(global, "closedLoopIntegralLimitHz", g.closedLoopIntegralLimitHz, 0.0f, 50.0f);
        setFloat(global, "closedLoopCorrectionLimitHz", g.closedLoopCorrectionLimitHz, 0.0f, 100.0f);
        setFloat(global, "closedLoopSlewLimitHzPerSec", g.closedLoopSlewLimitHzPerSec, 0.0f, 100.0f);
        setByte(global, "closedLoopDropoutAction", g.closedLoopDropoutAction, CLOSED_LOOP_DROPOUT_OPEN_LOOP, CLOSED_LOOP_DROPOUT_STOP);
        setBool(global, "closedLoopRequireSignalBeforeEngage", g.closedLoopRequireSignalBeforeEngage);
        setBool(global, "closedLoopRequireNearTargetBeforeEngage", g.closedLoopRequireNearTargetBeforeEngage);
        setFloat(global, "closedLoopEngageToleranceRpm", g.closedLoopEngageToleranceRpm, 0.01f, 20.0f);
        setByte(global, "closedLoopRampMode", g.closedLoopRampMode, CLOSED_LOOP_RAMP_DISABLED, CLOSED_LOOP_RAMP_TRACK);
        setFloat(global, "closedLoopRampKp", g.closedLoopRampKp, 0.0f, 5.0f);
        setFloat(global, "closedLoopRampCorrectionLimitHz", g.closedLoopRampCorrectionLimitHz, 0.0f, 20.0f);
        for (uint8_t i = 0; i < 3; i++) {
            ClosedLoopSpeedTuning& t = g.closedLoopTuning[i];
            if (!global["closedLoopDeadbandRpm"].isNull()) t.deadbandRpm = g.closedLoopDeadbandRpm;
            if (!global["closedLoopLockToleranceRpm"].isNull()) t.lockToleranceRpm = g.closedLoopLockToleranceRpm;
            if (!global["closedLoopLockTimeMs"].isNull()) t.lockTimeMs = g.closedLoopLockTimeMs;
            if (!global["closedLoopKp"].isNull()) t.kp = g.closedLoopKp;
            if (!global["closedLoopKi"].isNull()) t.ki = g.closedLoopKi;
            if (!global["closedLoopKd"].isNull()) t.kd = g.closedLoopKd;
            if (!global["closedLoopIntegralLimitHz"].isNull()) t.integralLimitHz = g.closedLoopIntegralLimitHz;
            if (!global["closedLoopCorrectionLimitHz"].isNull()) t.correctionLimitHz = g.closedLoopCorrectionLimitHz;
            if (!global["closedLoopSlewLimitHzPerSec"].isNull()) t.slewLimitHzPerSec = g.closedLoopSlewLimitHzPerSec;
            if (!global["closedLoopRampKp"].isNull()) t.rampKp = g.closedLoopRampKp;
            if (!global["closedLoopRampCorrectionLimitHz"].isNull()) t.rampCorrectionLimitHz = g.closedLoopRampCorrectionLimitHz;
        }
        setFloat(global, "closedLoopPitchSlewRpmPerSec", g.closedLoopPitchSlewRpmPerSec, 0.0f, 200.0f);
        setFloat(global, "closedLoopPitchResetThresholdRpm", g.closedLoopPitchResetThresholdRpm, 0.0f, 20.0f);
        setByte(global, "closedLoopPitchTargetMode", g.closedLoopPitchTargetMode, CLOSED_LOOP_PITCH_TARGET_FIXED, CLOSED_LOOP_PITCH_TARGET_FOLLOW);
        setUInt16(global, "closedLoopSaturationTimeMs", g.closedLoopSaturationTimeMs, 0, 60000);
        setByte(global, "closedLoopSaturationAction", g.closedLoopSaturationAction, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP);
        setFloat(global, "closedLoopPlausibilityMinRpm", g.closedLoopPlausibilityMinRpm, 0.0f, 120.0f);
        setFloat(global, "closedLoopPlausibilityMaxRpm", g.closedLoopPlausibilityMaxRpm, 1.0f, 200.0f);
        setByte(global, "closedLoopPlausibilityAction", g.closedLoopPlausibilityAction, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP);
        setUInt16(global, "closedLoopLockTimeoutMs", g.closedLoopLockTimeoutMs, 0, 60000);
        setByte(global, "closedLoopLockTimeoutAction", g.closedLoopLockTimeoutAction, CLOSED_LOOP_FAULT_IGNORE, CLOSED_LOOP_FAULT_STOP);
        setByte(global, "closedLoopAmpRecoveryMode", g.closedLoopAmpRecoveryMode, CLOSED_LOOP_AMP_RECOVERY_OFF, CLOSED_LOOP_AMP_RECOVERY_RESTORE);
        setUInt16(global, "closedLoopAmpRecoveryDelayMs", g.closedLoopAmpRecoveryDelayMs, 0, 30000);
#endif
        setByte(global, "bootSpeed", g.bootSpeed, 0, 3);
#if AMP_MONITOR_ENABLE
        setFloat(global, "ampTempWarnC", g.ampTempWarnC, AMP_TEMP_MIN_C, AMP_TEMP_MAX_C);
        setFloat(global, "ampTempShutdownC", g.ampTempShutdownC, AMP_TEMP_MIN_C, AMP_TEMP_MAX_C);
#endif
    }

    JsonArray speeds = doc["speeds"].as<JsonArray>();
    if (!speeds.isNull()) {
        for (size_t i = 0; i < 3 && i < speeds.size(); i++) {
            if (!speeds[i].is<JsonObject>()) {
                rejectJsonValue("speed entry", "an object");
                continue;
            }
            JsonObject speed = speeds[i].as<JsonObject>();
            if (speed.isNull()) continue;
            SpeedSettings& s = g.speeds[i];
            setFloat(speed, "frequency", s.frequency, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ);
            setFloat(speed, "minFrequency", s.minFrequency, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ);
            setFloat(speed, "maxFrequency", s.maxFrequency, MIN_OUTPUT_FREQUENCY_HZ, MAX_OUTPUT_FREQUENCY_HZ);
            JsonArray phase = speed["phaseOffset"].as<JsonArray>();
            if (!speed["phaseOffset"].isNull() && !speed["phaseOffset"].is<JsonArray>()) {
                rejectJsonValue("phaseOffset", "an array");
            }
            if (!phase.isNull()) {
                for (size_t p = 0; p < 4 && p < phase.size(); p++) {
                    if (!phase[p].is<float>()) {
                        rejectJsonValue("phaseOffset value", "a number");
                    } else {
                        s.phaseOffset[p] = clampFloatValue(phase[p].as<float>(), -360.0f, 360.0f);
                    }
                }
            }
            JsonArray gains = speed["channelAmplitude"].as<JsonArray>();
            if (!speed["channelAmplitude"].isNull() && !speed["channelAmplitude"].is<JsonArray>()) {
                rejectJsonValue("channelAmplitude", "an array");
            }
            if (!gains.isNull()) {
                for (size_t p = 0; p < 4 && p < gains.size(); p++) {
                    if (!gains[p].is<uint8_t>()) {
                        rejectJsonValue("channelAmplitude value", "an integer");
                    } else {
                        int gain = gains[p].as<int>();
                        if (gain < 50) gain = 50;
                        if (gain > 150) gain = 150;
                        s.channelAmplitude[p] = (uint8_t)gain;
                    }
                }
            }
            setFloat(speed, "softStartDuration", s.softStartDuration, 0.0f, 10.0f);
            setByte(speed, "reducedAmplitude", s.reducedAmplitude, 10, 100);
            setByte(speed, "amplitudeDelay", s.amplitudeDelay, 0, 60);
            setByte(speed, "startupKick", s.startupKick, 1, 4);
            setByte(speed, "startupKickDuration", s.startupKickDuration, 0, 15);
            setFloat(speed, "startupKickRampDuration", s.startupKickRampDuration, 0.0f, 15.0f);
            setByte(speed, "filterType", s.filterType, FILTER_NONE, FILTER_FIR);
            setFloat(speed, "iirAlpha", s.iirAlpha, 0.01f, 0.99f);
            setByte(speed, "firProfile", s.firProfile, FIR_GENTLE, FIR_AGGRESSIVE);
#if CLOSED_LOOP_SPEED_ENABLE
            ClosedLoopSpeedTuning& t = g.closedLoopTuning[i];
            setFloat(speed, "closedLoopDeadbandRpm", t.deadbandRpm, 0.0f, 5.0f);
            setFloat(speed, "closedLoopLockToleranceRpm", t.lockToleranceRpm, 0.01f, 5.0f);
            setUInt16(speed, "closedLoopLockTimeMs", t.lockTimeMs, 0, 30000);
            setFloat(speed, "closedLoopKp", t.kp, 0.0f, 20.0f);
            setFloat(speed, "closedLoopKi", t.ki, 0.0f, 20.0f);
            setFloat(speed, "closedLoopKd", t.kd, 0.0f, 20.0f);
            setFloat(speed, "closedLoopIntegralLimitHz", t.integralLimitHz, 0.0f, 50.0f);
            setFloat(speed, "closedLoopCorrectionLimitHz", t.correctionLimitHz, 0.0f, 100.0f);
            setFloat(speed, "closedLoopSlewLimitHzPerSec", t.slewLimitHzPerSec, 0.0f, 100.0f);
            setFloat(speed, "closedLoopRampKp", t.rampKp, 0.0f, 5.0f);
            setFloat(speed, "closedLoopRampCorrectionLimitHz", t.rampCorrectionLimitHz, 0.0f, 20.0f);
#endif
        }
    }

    if (!jsonMutationValid) {
        g = previous;
        sendError(400, jsonMutationError);
        return;
    }

    g.schemaVersion = SETTINGS_SCHEMA_VERSION;
    settings.normalize();
    motor.applySettings();
    if (doc["save"].as<bool>()) {
        // Protected save participates in the boot rollback mechanism.
        if (!settings.save(false, true)) {
            sendError(500, "Settings applied in RAM but could not be saved");
            return;
        }
    }

    handleSettingsGet();
}

void WebInterface::handleControl() {
    if (rejectOpenSetupAccess()) return;
    if (requireWriteAccess()) return;

    JsonDocument doc;
    if (!parseBody(doc)) return;
    const char* action = jsonText(doc["action"]);
    if (!action) {
        sendError(400, "action must be a string without NUL characters");
        return;
    }

    bool includeCalibration = false;
    bool restartNetwork = false;
    bool reboot = false;
    float calibrationCurrentHz = 0.0f;
    float calibrationProposedHz = 0.0f;
    float calibrationCorrectionHz = 0.0f;
    char calibrationMessage[128] = "";

    // Control actions execute immediately and return only an ok/error envelope.
    if (strcmp(action, "start") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Start blocked until braking completes");
            return;
        }
        if (errorHandler.hasCriticalError()) {
            sendError(423, "Start blocked by critical fault; correct the fault and reboot");
            return;
        }
        if (motor.isRelayTestMode()) {
            sendError(409, "Exit relay test before starting");
            return;
        }
        if (motor.isStandby()) motor.toggleStandby();
        motor.start();
    } else if (strcmp(action, "emergencyStop") == 0) {
        motor.endRelayTest();
        motor.emergencyStop();
    } else if (strcmp(action, "stop") == 0) {
        if (motor.isRelayTestMode()) motor.endRelayTest();
        motor.stop();
    } else if (strcmp(action, "toggleStartStop") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Start/stop change blocked until braking completes");
            return;
        }
        if (motor.isRelayTestMode()) {
            sendError(409, "Exit relay test before starting");
            return;
        }
        if (!motor.isRunning() && errorHandler.hasCriticalError()) {
            sendError(423, "Start blocked by critical fault; correct the fault and reboot");
            return;
        }
        if (motor.isStandby()) motor.toggleStandby();
        else motor.toggleStartStop();
    } else if (strcmp(action, "toggleStandby") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Standby blocked until braking completes");
            return;
        }
        if (motor.isStandby() && errorHandler.hasCriticalError()) {
            sendError(423, "Wake blocked by critical fault; correct the fault and reboot");
            return;
        }
        motor.toggleStandby();
    } else if (strcmp(action, "cycleSpeed") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Speed change blocked until braking completes");
            return;
        }
        motor.cycleSpeed();
    } else if (strcmp(action, "setSpeed") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Speed change blocked until braking completes");
            return;
        }
        if (!doc["speed"].is<int>()) {
            sendError(400, "speed must be an integer");
            return;
        }
        int speed = doc["speed"].as<int>();
        if (speed < SPEED_33 || speed > SPEED_78) {
            sendError(400, "speed must be 0 through 2");
            return;
        }
        if (speed == SPEED_78 && !settings.get().enable78rpm) {
            sendError(409, "78 RPM is disabled");
            return;
        }
        motor.setSpeed((SpeedMode)speed);
    } else if (strcmp(action, "resetPitch") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Pitch change blocked until braking completes");
            return;
        }
        motor.resetPitch();
    } else if (strcmp(action, "setPitch") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Pitch change blocked until braking completes");
            return;
        }
        if (!doc["pitch"].is<float>()) {
            sendError(400, "pitch must be a number");
            return;
        }
        motor.setPitch(doc["pitch"].as<float>());
#if CLOSED_LOOP_SPEED_ENABLE
    } else if (strcmp(action, "closedLoopReset") == 0) {
        motor.resetClosedLoop();
    } else if (strcmp(action, "closedLoopSetupStart") == 0) {
        speedFeedback.beginSetupCapture();
    } else if (strcmp(action, "closedLoopSetupApply") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Settings changes are blocked until braking completes");
            return;
        }
        SpeedFeedbackSetupStatus setup = speedFeedback.getSetupStatus();
        if (!setup.active || setup.suggestedCountsPerRev == 0) {
            sendError(409, "No closed-loop setup capture is ready to apply");
            return;
        }
        settings.get().closedLoopCountsPerRev = setup.suggestedCountsPerRev;
        if (settings.get().closedLoopSensorMode == CLOSED_LOOP_SENSOR_QUADRATURE) {
            settings.get().closedLoopReverseDirection = setup.suggestedReverseDirection;
        }
        speedFeedback.cancelSetupCapture();
        settings.normalize();
        motor.applySettings();
    } else if (strcmp(action, "closedLoopSetupStop") == 0) {
        speedFeedback.cancelSetupCapture();
    } else if (strcmp(action, "closedLoopTuneStart") == 0) {
        motor.beginClosedLoopTuning();
    } else if (strcmp(action, "closedLoopTuneNext") == 0) {
        motor.advanceClosedLoopTuning();
    } else if (strcmp(action, "closedLoopTuneApply") == 0) {
        char applied[120];
        if (!motor.applyClosedLoopTuningSuggestion(applied, sizeof(applied))) {
            sendError(409, applied);
            return;
        }
    } else if (strcmp(action, "closedLoopTuneStop") == 0) {
        motor.cancelClosedLoopTuning();
    } else if (strcmp(action, "closedLoopBasePreview") == 0) {
        includeCalibration = true;
        if (!motor.getBaseFrequencyCalibration(calibrationCurrentHz, calibrationProposedHz,
                calibrationCorrectionHz, calibrationMessage, sizeof(calibrationMessage))) {
            sendError(409, calibrationMessage);
            return;
        }
    } else if (strcmp(action, "closedLoopBaseApply") == 0 || strcmp(action, "closedLoopBaseSave") == 0) {
        includeCalibration = true;
        if (!motor.getBaseFrequencyCalibration(calibrationCurrentHz, calibrationProposedHz,
                calibrationCorrectionHz, calibrationMessage, sizeof(calibrationMessage))) {
            sendError(409, calibrationMessage);
            return;
        }
        if (!motor.applyBaseFrequencyCalibration(calibrationMessage, sizeof(calibrationMessage))) {
            sendError(409, calibrationMessage);
            return;
        }
        if (strcmp(action, "closedLoopBaseSave") == 0 && !settings.save(false, true)) {
            sendError(500, "Base frequency applied in RAM but could not be saved");
            return;
        }
#endif
    } else if (strcmp(action, "relayTest") == 0) {
        uint8_t relayStageCount = motor.getRelayTestStageCount();
        if (relayStageCount == 0) {
            sendError(409, "Relay test is not available in this output configuration");
            return;
        }
        if (!doc["stage"].is<int>()) {
            sendError(400, "stage must be an integer");
            return;
        }
        int stage = doc["stage"].as<int>();
        if (stage < 0 || stage >= relayStageCount) {
            sendError(400, "Relay test stage is out of range");
            return;
        }
        if (errorHandler.hasCriticalError()) {
            sendError(423, "Relay test blocked by critical fault");
            return;
        }
        if (!motor.isRelayTestMode() && !motor.beginRelayTest()) {
            sendError(409, "Stop motor before relay test");
            return;
        }
        motor.setRelayTestStage((uint8_t)stage);
    } else if (strcmp(action, "relayOff") == 0) {
        if (motor.getRelayTestStageCount() == 0) {
            sendError(409, "Relay test is not available in this output configuration");
            return;
        }
        motor.endRelayTest();
    } else if (strcmp(action, "resetRuntime") == 0) {
        if (!settings.resetTotalRuntime()) {
            sendError(500, "Failed to save runtime reset");
            return;
        }
        settings.resetSessionRuntime();
    } else if (strcmp(action, "factoryReset") == 0) {
        if (motor.isMoving()) {
            sendError(409, "Stop the motor before factory reset");
            return;
        }
        motor.emergencyStop();
        if (!settings.factoryReset()) {
            sendError(500, "Factory reset failed");
            return;
        }
        settings.load();
        motor.endRelayTest();
        motor.applySettings();
        if (!networkManager.resetDefaults()) {
            sendError(500, "Motor settings reset, but network defaults could not be saved");
            return;
        }
        clearAuthToken();
        restartNetwork = true;
    } else if (strcmp(action, "reboot") == 0) {
        reboot = true;
    } else {
        sendError(400, "Unknown action");
        return;
    }

    JsonDocument out;
    out["ok"] = true;
    if (includeCalibration) {
        JsonObject calibration = out["calibration"].to<JsonObject>();
        calibration["currentHz"] = calibrationCurrentHz;
        calibration["averageCorrectionHz"] = calibrationCorrectionHz;
        calibration["proposedHz"] = calibrationProposedHz;
        calibration["message"] = calibrationMessage;
    }
    sendJson(200, out);
    if (restartNetwork || reboot) _server.client().flush(WEB_REPLY_FLUSH_MS);
    if (restartNetwork) networkManager.restart();
    if (reboot) hal.watchdogReboot();
}

void WebInterface::handleNetworkGet(bool restarting) {
    // Network GET is allowed in open setup mode so the captive setup page can render current configuration. Password/PIN values are never returned.
    JsonDocument doc;
    const NetworkConfig& c = networkManager.getConfig();
    bool openSetup = isOpenSetupRequest();
    char ip[18] = "";
    char stationIp[18] = "";
    char apIp[18] = "";
    char mac[18] = "";
    char staticIp[18];
    char gateway[18];
    char subnet[18];
    char dns[18];
    String stationSsid;
    const char* ssid = c.ssid;

    if (!openSetup && networkManager.isConnected()) {
        formatIpAddress(WiFi.localIP(), stationIp, sizeof(stationIp));
        strncpy(ip, stationIp, sizeof(ip));
        ip[sizeof(ip) - 1] = 0;
        stationSsid = WiFi.SSID();
        ssid = stationSsid.c_str();
    }
    if (networkManager.isApActive()) {
        formatIpAddress(WiFi.softAPIP(), apIp, sizeof(apIp));
        if (ip[0] == 0) strncpy(ip, apIp, sizeof(ip));
        ip[sizeof(ip) - 1] = 0;
        if (openSetup || !networkManager.isConnected()) ssid = c.apSsid;
    }
    formatIpBytes(c.staticIp, staticIp, sizeof(staticIp));
    formatIpBytes(c.gateway, gateway, sizeof(gateway));
    formatIpBytes(c.subnet, subnet, sizeof(subnet));
    formatIpBytes(c.dns, dns, sizeof(dns));

    doc["available"] = networkManager.isAvailable();
    doc["enabled"] = networkManager.isEnabled();
    doc["connected"] = networkManager.isConnected();
    doc["apActive"] = networkManager.isApActive();
    doc["status"] = restarting ? "Restarting network" : networkManager.statusText();
    doc["restarting"] = restarting;
    doc["ip"] = ip;
    doc["ssid"] = ssid;
    if (!openSetup) {
        formatMacAddress(mac, sizeof(mac));
        doc["modeText"] = networkModeName(c.mode);
        doc["standbyModeText"] = networkStandbyModeName(c.standbyMode);
        doc["ecoStandbySuspended"] = networkManager.isEcoStandbySuspended();
        doc["stationIp"] = stationIp;
        doc["apIp"] = apIp;
        doc["mac"] = mac;
        doc["rssi"] = networkManager.rssi();
        doc["clients"] = networkManager.connectedClientCount();
    }

    JsonObject config = doc["config"].to<JsonObject>();
    config["enabled"] = c.enabled;
    config["mode"] = c.mode;
    config["hostname"] = c.hostname;
    config["ssid"] = c.ssid;
    config["hiddenSsid"] = c.hiddenSsid;
    config["password"] = "";
    config["passwordSet"] = c.password[0] != 0;
    config["dhcp"] = c.dhcp;
    config["staticIp"] = staticIp;
    config["gateway"] = gateway;
    config["subnet"] = subnet;
    config["dns"] = dns;
    config["apFallback"] = c.apFallback;
    config["apSsid"] = c.apSsid;
    config["apPassword"] = "";
    config["apPasswordSet"] = c.apPassword[0] != 0;
    config["apChannel"] = c.apChannel;
    if (!openSetup) {
        config["standbyMode"] = c.standbyMode;
        config["readOnlyMode"] = c.readOnlyMode;
        config["deviceLockEnabled"] = c.deviceLockEnabled;
        config["webPin"] = "";
        config["webPinSet"] = c.webPin[0] != 0;
        config["webHomePage"] = c.webHomePage;
    }

    sendJson(200, doc);
}

void WebInterface::handleNetworkPost() {
    // Open setup mode can edit only network connection fields; full UI mode also allows web PIN, read-only mode, lock, and home-page preferences.
    bool openSetup = isOpenSetupRequest();
    if (!openSetup && requireWriteAccess()) return;

    JsonDocument doc;
    if (!parseBody(doc)) return;

    NetworkConfig& c = networkManager.getConfig();
    NetworkConfig updated = c;
    JsonObject fields = doc.as<JsonObject>();
    beginJsonMutation();

    const char* ipKeys[] = {"staticIp", "gateway", "subnet", "dns"};
    uint8_t* ipTargets[] = {updated.staticIp, updated.gateway, updated.subnet, updated.dns};
    for (uint8_t i = 0; i < 4; i++) {
        if (!fields[ipKeys[i]].isNull() && !parseIpString(jsonText(fields[ipKeys[i]]), ipTargets[i])) {
            rejectJsonValue(ipKeys[i], "a valid IPv4 address");
        }
    }

    bool clearPassword = false;
    bool clearApPassword = false;
    setBool(fields, "clearPassword", clearPassword);
    setBool(fields, "clearApPassword", clearApPassword);
    setBool(fields, "enabled", updated.enabled);
    setByte(fields, "mode", updated.mode, NETWORK_MODE_AP, NETWORK_MODE_STA_AP);
    setBool(fields, "dhcp", updated.dhcp);
    setBool(fields, "hiddenSsid", updated.hiddenSsid);
    setBool(fields, "apFallback", updated.apFallback);
    setByte(fields, "apChannel", updated.apChannel, 1, 13);
    copyJsonString(fields, "hostname", updated.hostname, sizeof(updated.hostname));
    copyJsonString(fields, "ssid", updated.ssid, sizeof(updated.ssid), 0, true);
    copyJsonString(fields, "password", updated.password, sizeof(updated.password), 8);
    copyJsonString(fields, "apSsid", updated.apSsid, sizeof(updated.apSsid));
    copyJsonString(fields, "apPassword", updated.apPassword, sizeof(updated.apPassword), 8);
    if (clearPassword) memset(updated.password, 0, sizeof(updated.password));
    if (clearApPassword) memset(updated.apPassword, 0, sizeof(updated.apPassword));

    if (!openSetup) {
        setByte(fields, "standbyMode", updated.standbyMode, NETWORK_STANDBY_NETWORK, NETWORK_STANDBY_ECO);
        setBool(fields, "readOnlyMode", updated.readOnlyMode);
        setBool(fields, "deviceLockEnabled", updated.deviceLockEnabled);
        setByte(fields, "webHomePage", updated.webHomePage, 0, WEB_HOME_PAGE_COUNT - 1);
        copyJsonString(fields, "webPin", updated.webPin, sizeof(updated.webPin), 4);
    }

    if (!jsonMutationValid) {
        sendError(400, jsonMutationError);
        return;
    }

    NetworkConfig previous = c;
    c = updated;
    if (!networkManager.save()) {
        c = previous;
        sendError(500, "Network settings could not be saved");
        return;
    }

    if (previous.deviceLockEnabled != c.deviceLockEnabled) {
        networkManager.setDeviceLockEnabled(c.deviceLockEnabled);
    }
    if (strcmp(previous.webPin, c.webPin) != 0) {
        clearAuthToken();
        networkManager.lockDevice();
    } else if (!networkManager.isWebAccessLocked()) {
        clearAuthToken();
    }

    // Leave the radio running for changes that only affect web access or preferences.
    bool restart = previous.enabled != c.enabled || previous.mode != c.mode ||
                   previous.dhcp != c.dhcp || previous.hiddenSsid != c.hiddenSsid ||
                   previous.apFallback != c.apFallback || previous.apChannel != c.apChannel ||
                   previous.standbyMode != c.standbyMode ||
                   strcmp(previous.hostname, c.hostname) != 0 || strcmp(previous.ssid, c.ssid) != 0 ||
                   strcmp(previous.password, c.password) != 0 || strcmp(previous.apSsid, c.apSsid) != 0 ||
                   strcmp(previous.apPassword, c.apPassword) != 0 ||
                   memcmp(previous.staticIp, c.staticIp, sizeof(c.staticIp)) != 0 ||
                   memcmp(previous.gateway, c.gateway, sizeof(c.gateway)) != 0 ||
                   memcmp(previous.subnet, c.subnet, sizeof(c.subnet)) != 0 ||
                   memcmp(previous.dns, c.dns, sizeof(c.dns)) != 0;
    handleNetworkGet(restart);
    if (restart) {
        _server.client().flush(WEB_REPLY_FLUSH_MS);
        networkManager.restart();
    }
}

void WebInterface::handleNetworkScan() {
    if (rejectCrossOriginWrite()) return;
    static bool scanStarted = false;
    static uint32_t scanStartMs = 0;
    JsonDocument doc;

    int count = WiFi.scanComplete();
    if (_server.hasArg("start") && count != -1) count = WiFi.scanNetworks(true);
    if (count == -1 && !scanStarted) {
        scanStartMs = millis();
        scanStarted = true;
    }

    if (count == -1 && millis() - scanStartMs < 10000) {
        doc["scanning"] = true;
        sendJson(200, doc);
        return;
    }
    if (count < 0) {
        scanStarted = false;
        sendError(503, "Wi-Fi scan did not complete");
        return;
    }

    doc["scanning"] = false;
    JsonArray networks = doc["networks"].to<JsonArray>();
    for (int i = 0; i < count; i++) {
        JsonObject network = networks.add<JsonObject>();
        const char* ssid = WiFi.SSID(i);
        network["ssid"] = ssid ? ssid : "";
        network["rssi"] = WiFi.RSSI(i);
        network["channel"] = WiFi.channel(i);
        network["encryption"] = WiFi.encryptionType(i);
    }
    scanStarted = false;
    sendJson(200, doc);
}

void WebInterface::handleDiagnosticsGet() {
    if (rejectOpenSetupAccess()) return;

    // Diagnostics is intentionally read-only and broad: build flags, pins, storage-file presence, network state, and runtime metrics.
    JsonDocument doc;
    doc["firmware"] = FIRMWARE_VERSION;
    doc["buildDate"] = BUILD_DATE;
    doc["safeMode"] = safeModeActive;
    doc["sessionId"] = errorHandler.getSessionId();
    doc["apiVersion"] = WEB_API_VERSION;

    JsonObject flags = doc["flags"].to<JsonObject>();
    flags["NETWORK_ENABLE"] = NETWORK_ENABLE;
    flags["AMP_MONITOR_ENABLE"] = AMP_MONITOR_ENABLE;
    flags["ENABLE_STANDBY"] = ENABLE_STANDBY;
    flags["ENABLE_MUTE_RELAYS"] = ENABLE_MUTE_RELAYS;
    flags["ENABLE_DPDT_RELAYS"] = ENABLE_DPDT_RELAYS;
    flags["ENABLE_4_CHANNEL_SUPPORT"] = ENABLE_4_CHANNEL_SUPPORT;
    flags["PITCH_CONTROL_ENABLE"] = PITCH_CONTROL_ENABLE;
    flags["CLOSED_LOOP_SPEED_ENABLE"] = CLOSED_LOOP_SPEED_ENABLE;
    flags["SERIAL_MONITOR_ENABLE"] = SERIAL_MONITOR_ENABLE;
    flags["SETTINGS_SCHEMA_VERSION"] = SETTINGS_SCHEMA_VERSION;
    flags["NETWORK_CONFIG_VERSION"] = NETWORK_CONFIG_VERSION;
    flags["OUTPUT_STAGE_TYPE"] = OUTPUT_STAGE_TYPE;
    flags["POWER_STAGE_FAULT_ENABLE"] = POWER_STAGE_FAULT_ENABLE;
    flags["POWER_STAGE_SHARED_ENABLE"] = POWER_STAGE_SHARED_ENABLE;
    flags["POWER_STAGE_PHASE_ENABLES"] = POWER_STAGE_PHASE_ENABLES;
    flags["POWER_STAGE_SLEEP_ENABLE"] = POWER_STAGE_SLEEP_ENABLE;
    flags["POWER_STAGE_RESET_ENABLE"] = POWER_STAGE_RESET_ENABLE;
    flags["POWER_STAGE_SHARED_ENABLE_FAULT"] = POWER_STAGE_ENABLE_FAULT_SHARED_OPEN_DRAIN;
    flags["DISPLAY_DRIVER"] = DISPLAY_DRIVER;
    flags["DISPLAY_TRANSPORT"] = DISPLAY_TRANSPORT;
    flags["DISPLAY_WIRING_PROFILE"] = DISPLAY_WIRING_PROFILE;
    flags["DISPLAY_MAX_FPS"] = DISPLAY_MAX_FPS;

    JsonObject displayInfo = doc["display"].to<JsonObject>();
    displayInfo["driver"] = displayManager.driverName();
    displayInfo["transport"] = displayManager.transportName();
    displayInfo["wiringProfile"] = displayManager.wiringProfileName();
    displayInfo["width"] = displayManager.physicalWidth();
    displayInfo["height"] = displayManager.physicalHeight();
    displayInfo["available"] = displayManager.isAvailable();
    displayInfo["powered"] = displayManager.isPowered();
    DisplayCapabilities displayCapabilities = displayManager.capabilities();
    displayInfo["physicalPanel"] = displayCapabilities.physicalPanel;
    displayInfo["powerControl"] = displayCapabilities.powerControl;
    displayInfo["brightnessControl"] = displayCapabilities.brightnessControl;
    displayInfo["colourPanel"] = displayCapabilities.colourPanel;

    JsonObject pins = doc["pins"].to<JsonObject>();
    pins["PWM A"] = PIN_PWM_PHASE_A;
    pins["PWM B"] = PIN_PWM_PHASE_B;
    pins["PWM C"] = PIN_PWM_PHASE_C;
#if ENABLE_4_CHANNEL_SUPPORT
    pins["PWM D"] = PIN_PWM_PHASE_D;
#endif
#if DISPLAY_DRIVER != DISPLAY_DRIVER_NONE
#if DISPLAY_TRANSPORT == DISPLAY_TRANSPORT_I2C
    pins["Display SDA"] = PIN_I2C0_SDA;
    pins["Display SCL"] = PIN_I2C0_SCL;
#else
    pins["Display SCK"] = PIN_DISPLAY_SPI_SCK;
    pins["Display MOSI"] = PIN_DISPLAY_SPI_MOSI;
    pins["Display D/C"] = PIN_DISPLAY_DC;
#if PIN_DISPLAY_CS >= 0
    pins["Display CS"] = PIN_DISPLAY_CS;
#endif
#endif
#if PIN_DISPLAY_RESET >= 0
    pins["Display reset"] = PIN_DISPLAY_RESET;
#endif
#if PIN_DISPLAY_BACKLIGHT >= 0
    pins["Display backlight"] = PIN_DISPLAY_BACKLIGHT;
#endif
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_3PWM_BRIDGE
#if POWER_STAGE_SHARED_ENABLE
    pins["Driver enable"] = PIN_POWER_STAGE_ENABLE;
#endif
#if POWER_STAGE_FAULT_ENABLE
#if POWER_STAGE_ENABLE_FAULT_SHARED_OPEN_DRAIN
    pins["Driver enable/fault"] = PIN_POWER_STAGE_ENABLE;
#else
    pins["Driver fault"] = PIN_POWER_STAGE_FAULT;
#endif
#endif
#if POWER_STAGE_PHASE_ENABLES
    pins["Driver enable A"] = PIN_POWER_STAGE_PHASE_ENABLE_A;
    pins["Driver enable B"] = PIN_POWER_STAGE_PHASE_ENABLE_B;
    pins["Driver enable C"] = PIN_POWER_STAGE_PHASE_ENABLE_C;
#endif
#if POWER_STAGE_SLEEP_ENABLE
    pins["Driver sleep"] = PIN_POWER_STAGE_SLEEP;
#endif
#if POWER_STAGE_RESET_ENABLE
    pins["Driver reset"] = PIN_POWER_STAGE_RESET;
#endif
#endif
#if CLOSED_LOOP_SPEED_ENABLE
    pins["Speed sensor A"] = PIN_SPEED_SENSOR_A;
    pins["Speed sensor B"] = PIN_SPEED_SENSOR_B;
#endif
#if OUTPUT_STAGE_TYPE == OUTPUT_STAGE_LINEAR_PWM
    pins["Relay standby"] = PIN_RELAY_STANDBY;
#if ENABLE_MUTE_RELAYS
#if ENABLE_DPDT_RELAYS
    pins["DPDT relay 1"] = PIN_RELAY_DPDT_1;
    pins["DPDT relay 2"] = PIN_RELAY_DPDT_2;
#else
    pins["Mute A"] = PIN_MUTE_PHASE_A;
    pins["Mute B"] = PIN_MUTE_PHASE_B;
    pins["Mute C"] = PIN_MUTE_PHASE_C;
#if ENABLE_4_CHANNEL_SUPPORT
    pins["Mute D"] = PIN_MUTE_PHASE_D;
#endif
#endif
#endif
#endif
#if AMP_MONITOR_ENABLE
    pins["Amp temp"] = PIN_AMP_TEMP;
    pins["Amp thermal OK"] = PIN_AMP_THERM_OK;
#endif

    JsonObject system = doc["system"].to<JsonObject>();
    populateSystemMetrics(system);

    JsonObject network = doc["network"].to<JsonObject>();
    const NetworkConfig& cfg = networkManager.getConfig();
    char ip[18] = "";
    char stationIp[18] = "";
    char apIp[18] = "";
    char mac[18] = "";
    String stationSsid;
    const char* ssid = cfg.ssid;
    if (networkManager.isConnected()) {
        formatIpAddress(WiFi.localIP(), stationIp, sizeof(stationIp));
        strncpy(ip, stationIp, sizeof(ip));
        ip[sizeof(ip) - 1] = 0;
        stationSsid = WiFi.SSID();
        ssid = stationSsid.c_str();
    }
    if (networkManager.isApActive()) {
        formatIpAddress(WiFi.softAPIP(), apIp, sizeof(apIp));
        if (ip[0] == 0) strncpy(ip, apIp, sizeof(ip));
        ip[sizeof(ip) - 1] = 0;
        if (!networkManager.isConnected()) ssid = cfg.apSsid;
    }
    formatMacAddress(mac, sizeof(mac));
    network["status"] = networkManager.statusText();
    network["mode"] = networkModeName(cfg.mode);
    network["ip"] = ip;
    network["stationIp"] = stationIp;
    network["apIp"] = apIp;
    network["ssid"] = ssid;
    network["mac"] = mac;
    network["rssi"] = networkManager.rssi();
    network["clients"] = networkManager.connectedClientCount();
    network["readOnlyMode"] = cfg.readOnlyMode;
    network["deviceLockEnabled"] = cfg.deviceLockEnabled;
    network["deviceLocked"] = networkManager.isDeviceLocked();
    network["hiddenSsid"] = cfg.hiddenSsid;
    network["standbyMode"] = cfg.standbyMode;
    network["standbyModeText"] = networkStandbyModeName(cfg.standbyMode);
    network["ecoStandbySuspended"] = networkManager.isEcoStandbySuspended();

    JsonObject files = doc["files"].to<JsonObject>();
    files["settings"] = LittleFS.exists("/settings.bin");
    files["knownGood"] = LittleFS.exists("/settings_good.bin");
    files["bootMarker"] = LittleFS.exists("/settings_boot.bin");
    files["network"] = LittleFS.exists("/network.bin");
    files["errors"] = LittleFS.exists("/error.log");
    JsonArray presets = files["presets"].to<JsonArray>();
    for (int i = 0; i < MAX_PRESET_SLOTS; i++) {
        JsonObject preset = presets.add<JsonObject>();
        char path[24];
        snprintf(path, sizeof(path), "/preset_%d.bin", i);
        preset["slot"] = i;
        preset["stored"] = LittleFS.exists(path);
    }

    JsonObject amp = doc["amp"].to<JsonObject>();
#if AMP_MONITOR_ENABLE
    amp["enabled"] = true;
    amp["temperatureC"] = ampMonitor.getTemperatureC();
    amp["thermalOk"] = ampMonitor.isThermalOk();
    amp["shutdown"] = ampMonitor.isShutdown();
    amp["warnC"] = settings.get().ampTempWarnC;
    amp["shutdownC"] = settings.get().ampTempShutdownC;
#else
    amp["enabled"] = false;
#endif

    sendJson(200, doc);
}

void WebInterface::handlePresetsGet() {
    if (rejectOpenSetupAccess()) return;

    JsonDocument doc;
    JsonArray presets = doc["presets"].to<JsonArray>();
    for (int i = 0; i < MAX_PRESET_SLOTS; i++) {
        JsonObject preset = presets.add<JsonObject>();
        preset["slot"] = i;
        preset["name"] = settings.getPresetName(i);
        preset["stored"] = presetSlotExists(i);
    }
    sendJson(200, doc);
}

void WebInterface::handlePresetPost() {
    if (rejectOpenSetupAccess()) return;

    JsonDocument doc;
    if (!parseBody(doc)) return;
    JsonVariant slotValue = doc["slot"];
    if (!slotValue.is<int>()) {
        sendError(400, "Preset slot must be an integer");
        return;
    }
    int slot = slotValue.as<int>();
    if (slot < 0 || slot >= MAX_PRESET_SLOTS) {
        sendError(400, "Preset slot must be 0 through 4");
        return;
    }
    const char* action = jsonText(doc["action"]);
    if (!action) {
        sendError(400, "Missing action");
        return;
    }

    // Export is permitted without write access so backups still work in read-only mode. Every mutating action requires an unlock token.
    bool readOnlyAction = strcmp(action, "export") == 0;
    if (!readOnlyAction && requireWriteAccess()) return;

    JsonDocument out;
    out["ok"] = true;
    if (strcmp(action, "load") == 0) {
        if (motor.getState() == STATE_STOPPING) {
            sendError(409, "Preset load is blocked until braking completes");
            return;
        }
        if (!settings.loadPreset(slot)) {
            sendError(404, "Preset slot is empty");
            return;
        }
        motor.applySettings();
        if (!settings.save(false, true)) {
            sendError(500, "Preset loaded in RAM but could not be saved");
            return;
        }
    } else if (strcmp(action, "save") == 0) {
        if (!settings.savePreset(slot)) {
            sendError(500, "Preset could not be saved");
            return;
        }
    } else if (strcmp(action, "rename") == 0) {
        const char* name = jsonText(doc["name"]);
        if (!name) {
            sendError(400, "Preset name must be a string");
            return;
        }
        if (!settings.renamePreset(slot, name)) {
            sendError(500, "Preset name could not be saved");
            return;
        }
    } else if (strcmp(action, "clear") == 0) {
        if (!settings.resetPreset(slot)) {
            sendError(500, "Preset could not be cleared");
            return;
        }
    } else if (strcmp(action, "export") == 0) {
        if (!presetSlotExists(slot)) {
            sendError(404, "Preset slot is empty");
            return;
        }
        String exported;
        if (!settings.exportPresetToJSON(slot, exported)) {
            sendError(500, "Preset export failed");
            return;
        }
        out["json"] = exported;
    } else if (strcmp(action, "import") == 0) {
        const char* json = jsonText(doc["json"]);
        if (!json || !settings.importPresetFromJSON(slot, String(json))) {
            sendError(400, "Preset import failed");
            return;
        }
    } else {
        sendError(400, "Unknown preset action");
        return;
    }
    sendJson(200, out);
}

void WebInterface::handleErrorsGet() {
    if (rejectOpenSetupAccess()) return;

    // Error lines are already capped by ErrorHandler; return them as strings so the browser can render without parsing log text.
    JsonDocument doc;
    std::vector<String> lines;
    errorHandler.getLogLines(lines);
    JsonArray out = doc["lines"].to<JsonArray>();
    for (const auto& line : lines) out.add(line);
    doc["critical"] = errorHandler.hasCriticalError();
    sendJson(200, doc);
}

void WebInterface::handleErrorsPost() {
    if (rejectOpenSetupAccess()) return;
    if (rejectCrossOriginWrite()) return;
    if (requireWriteAccess()) return;
    if (_rawBodyError != 0 || _rawBodyLength != 0) {
        sendError(400, "Error log clear does not take a request body");
        return;
    }

    if (!errorHandler.clearLogs()) {
        sendError(500, "Error log clear failed");
        return;
    }
    JsonDocument doc;
    doc["ok"] = true;
    sendJson(200, doc);
}

void WebInterface::handleNotFound() {
    if (_server.uri().startsWith("/api/")) {
        sendError(404, "Not found");
        return;
    }

    handleRoot();
}

#else

WebInterface::WebInterface()
    : _started(false) {
}

void WebInterface::begin() {
    _started = false;
}

void WebInterface::update() {
}

bool WebInterface::isStarted() const {
    return false;
}

#endif
