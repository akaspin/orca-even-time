# /// script
# requires-python = ">=3.12"
# dependencies = ["numpy"]
#
# [tool.orcaslicer.plugin]
# name = "Even Time"
# description = "Smooths the layer-time graph of the whole slice with a sacrificial tower: its own beside the part, or the prime tower of a multi-filament print, continued to the top. Has to be the last plugin in the list."
# author = "akaspin"
# version = "0.1.8"
# type = "slicing-pipeline"
# ///
"""Even Time (slicing pipeline, psGCodePostProcess)."""
import gc
import importlib.util
import json
import os
import sys
import traceback

_CORE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "core")
if os.path.isdir(_CORE) and _CORE not in sys.path:
    sys.path.insert(0, _CORE)

import orca


def _load(name, file):
    # own names: Orca imports the Even Speed package as `even_speed`
    mod = sys.modules.get(name)
    if mod is None:
        spec = importlib.util.spec_from_file_location(name, os.path.join(_CORE, file))
        mod = importlib.util.module_from_spec(spec)
        sys.modules[name] = mod
        spec.loader.exec_module(mod)
    return mod


# the same as OPTIONS in the core; not read from there: Orca asks for them while it loads the plugin,
# and an import at that moment brings up a permission dialog
_DEFAULTS = {"slope": 3.0, "level": 0.0, "max_s": 60.0, "speed_min": 5.0, "pause": True, "gap": 6.0, "inside": False}

_CONFIG_UI = """
<style>
  body { font: 13px var(--orca-font, -apple-system, sans-serif); color: var(--orca-fg, #222);
         background: var(--orca-bg, #fff); margin: 0; padding: 4px 8px; }
  .row { display: grid; grid-template-columns: 190px 270px 1fr; align-items: center; gap: 10px;
         padding: 7px 0; border-bottom: 1px solid var(--orca-border, #ddd); }
  label { font-weight: 600; }
  label.more { cursor: pointer; justify-self: start; border-bottom: 1px dotted var(--orca-muted, #888); }
  label.more:hover, label.more.open { color: var(--orca-accent, #009688); border-color: currentColor; }
  label.more:focus-visible { outline: 2px solid var(--orca-accent, #009688); outline-offset: 2px; }
  .look { padding: 10px 0 14px; border-bottom: 1px solid var(--orca-border, #ddd); }
  .look img { display: block; width: 100%; max-width: 900px; border-radius: 4px; }
  .look div { margin-top: 8px; user-select: text; -webkit-user-select: text; }
  .hint { color: var(--orca-muted, #888); font-size: 12px; }
  input[type=number] { width: 96px; padding: 3px 6px; font: inherit; color: inherit;
         background: var(--orca-bg, #fff); border: 1px solid var(--orca-border, #ccc); border-radius: 4px; }
  input[type=range] { width: 170px; margin: 0; vertical-align: middle; accent-color: var(--orca-accent, #009688); }
  input:disabled { opacity: .5; }
  .row > span:nth-child(2) { white-space: nowrap; }
  .row > span.checks { white-space: normal; display: flex; flex-direction: column; gap: 3px; }
  .checks label { font-weight: 400; }
  .unit { margin-left: 4px; color: var(--orca-muted, #888); }
  details { margin-top: 10px; }
  summary { cursor: pointer; font-weight: 600; padding: 4px 0; }
  .bar { display: flex; justify-content: flex-end; gap: 10px; margin-top: 18px; }
  button { font: inherit; padding: 6px 18px; border-radius: 4px; border: 1px solid var(--orca-border, #ccc);
           background: var(--orca-bg, #eee); color: inherit; cursor: pointer; }
  button.main { background: var(--orca-accent, #009688); color: var(--orca-accent-fg, #fff); border-color: transparent; }
  button:disabled { opacity: .45; cursor: default; }
  input.bad { border-color: #c62828; }
  #note { margin-right: auto; align-self: center; }
  #note.bad { color: #c62828; }
</style>
<div class="row"><label for="power">Smoothing</label>
  <span><input type="range" id="power" min="0" max="4" step="1"><span class="unit" id="power_name"></span></span>
  <span class="hint" id="power_hint"></span></div>
<details id="more"><summary>Set the gradient by hand</summary>
<div class="row"><label for="slope">Steepest change</label>
  <span><input type="number" id="slope" min="0.5" max="50" step="0.5"><span class="unit">%/mm</span></span>
  <span class="hint">how much the layer time may change per millimetre of height. Lower = a longer, softer gradient and more time added; too high = soft bands on the walls</span></div>
<div class="row"><label for="level">Level around a slow layer</label>
  <span><input type="number" id="level" min="0" max="1000" step="1"><span class="unit">mm</span></span>
  <span class="hint">the layers so far above and below a single slow layer (a bridge, a solid layer) on an even wall take as long as it does, the gradient begins after that; 0 = the gradient begins at once</span></div>
<div class="row"><label for="max_s">Full effect up to</label>
  <span><input type="number" id="max_s" min="5" max="600" step="5"><span class="unit">s</span></span>
  <span class="hint">the longer a layer takes beyond this, the less a step in its time shows, and the bigger a step is left; lower = less time added on slow prints</span></div>
</details>
<div class="row"><label for="speed_min">Slowest tower speed</label>
  <span><input type="number" id="speed_min" min="2" max="500" step="1"><span class="unit">mm/s</span></span>
  <span class="hint">short layers slow the tower down to this. The fastest speed, the shape and the filling come from Orca's prime tower settings (Multimaterial), even with the prime tower off</span></div>
<div class="row"><label for="pause">Pause above the tower</label>
  <span><input type="checkbox" id="pause"></span>
  <span class="hint">where the slowest tower is not enough; off: such layers stay shorter</span></div>
<div class="row"><label for="inside">Slow potentially inside details first</label>
  <span><input type="checkbox" id="inside"></span>
  <span class="hint">walls and floors inside pockets, holes and boxes slow down where a layer is short of time, the tower takes only the rest. Their looks suffer: leave it off for a vase or an open box. To choose the places yourself, mark them with a filament, see the README</span></div>
<div class="row"><label for="gap">Distance to the part</label>
  <span><input type="number" id="gap" min="2" max="100" step="1"><span class="unit">mm</span></span>
  <span class="hint">with one filament the tower stands so far beside the parts, or on the free spot between them if there is no room beside. With several, move Orca's own prime tower</span></div>
<div class="bar">
  <span id="note" class="hint" role="status"></span>
  <button id="restore">Restore defaults</button>
  <button id="save" class="main" disabled>Save</button>
</div>
<script>
  var DEF = __DEFAULTS__;
  var $ = function (id) { return document.getElementById(id); };
  var KEYS = Object.keys(DEF), saved = {};
  // the slider only fills in the two numbers below it: [name, steepest change, full effect up to]
  var POWER = [["Light", 6, 30, "less time added, slow layers may stay visible"], ["Normal", 3, 60, "for most parts"],
               ["Strong", 3, 120, "slow layers of big parts leave half the step, hours more on a print of many hours"],
               ["Very strong", 3, 300, "a quarter of the step, about half as long again on a big part"],
               ["Full", 3, 600, "every layer counts in full: the evenest wall, a big part can take twice as long"]];
  function power() {
    var k = POWER.findIndex(function (p) { return p[1] === parseFloat($("slope").value) && p[2] === parseFloat($("max_s").value); });
    if (k >= 0) $("power").value = k;
    $("power").style.opacity = k < 0 ? .5 : 1;
    $("power_name").textContent = k < 0 ? "By hand" : POWER[k][0];
    $("power_hint").textContent = k < 0 ? "the two numbers below are your own; move the slider to replace them" : POWER[k][3];
    if (k < 0) $("more").open = true;
  }
  function read() {
    var c = {};
    KEYS.forEach(function (k) {
      if (typeof DEF[k] === "boolean") { c[k] = $(k).checked; return; }
      var v = parseFloat($(k).value), e = $(k);
      c[k] = isFinite(v) ? Math.min(+e.max, Math.max(+e.min, v)) : DEF[k];
    });
    return c;
  }
  // A decimal comma: WebKit drops it from a number field, and 0,35 became 35.
  function comma(e, t) {
    if (e.target.type !== "number" || t.indexOf(",") < 0) return;
    e.preventDefault();
    document.execCommand("insertText", false, t.trim().replace(",", "."));
  }
  document.addEventListener("keydown", function (e) { if (!e.metaKey && !e.ctrlKey) comma(e, e.key); });
  document.addEventListener("paste", function (e) { comma(e, e.clipboardData.getData("text/plain")); });
  // Save is off for a reason, and the page says which.
  var justSaved = false;
  function fault() {
    var text = "";
    document.querySelectorAll("input[type=number]").forEach(function (e) {
      var v = e.validity, own = e.min === "-1" && e.value < 0 && e.value > -1;
      var bad = !e.disabled && (v.badInput || v.rangeUnderflow || v.rangeOverflow || own || e.value === "");
      e.classList.toggle("bad", bad);
      if (bad && !text) text = document.querySelector("label[for=" + (e.id === "speed_max" ? "speed_min" : e.id) + "]").textContent + ": " +
        (e.min === "-1" ? "-1, or 0" : e.min) + " to " + e.max;
    });
    return text;
  }
  function note(ro, dirty) {
    var f = ro ? "" : fault(), n = document.getElementById("note");
    if (dirty) justSaved = false;
    n.className = f ? "hint bad" : "hint";
    n.textContent = ro ? "These settings are read-only" : f || (dirty ? "Not saved yet" : justSaved ? "Saved" : "Nothing changed");
    document.getElementById("save").disabled = ro || !!f || !dirty;
  }
  function refresh() {
    var ctx = window.orca.getContext() || {}, ro = ctx.readOnly === true;
    KEYS.concat("power").forEach(function (k) { $(k).disabled = ro; });
    power();
    note(ro, JSON.stringify(read()) !== JSON.stringify(saved));
    $("restore").disabled = ro || (ctx.scope === "preset" && !ctx.hasPresetOverride);
  }
  function show(cfg) {
    var c = Object.assign({}, DEF, cfg || {});
    KEYS.forEach(function (k) { if (typeof DEF[k] === "boolean") $(k).checked = c[k] !== false; else $(k).value = c[k]; });
    saved = read();
    refresh();
  }
  $("power").addEventListener("input", function () {
    var p = POWER[+$("power").value];
    $("slope").value = p[1]; $("max_s").value = p[2]; refresh();
  });
  KEYS.forEach(function (k) { $(k).addEventListener("input", refresh); $(k).addEventListener("change", refresh); });
  $("save").addEventListener("click", function () { var c = read(); justSaved = true; window.orca.saveConfig(c); });
  $("restore").addEventListener("click", function () { window.orca.restoreDefaults(); });
  // Orca lets no link out of this page, so the name of a setting opens its picture right here.
  var GUIDE = "github.com/akaspin/orca-even-time", PICS = "https://raw.githubusercontent.com/akaspin/orca-even-time/main/docs/img/settings/";
  document.querySelectorAll(".row > label").forEach(function (name) {
    var slug = name.textContent.toLowerCase().replace(/ /g, "-");
    name.className = "more"; name.tabIndex = 0; name.title = "Show what it does";
    name.setAttribute("role", "button"); name.setAttribute("aria-expanded", "false");
    function toggle(e) {
      e.preventDefault();                                        // a click on a name must not switch its tick
      var was = document.querySelector(".look"), open = name.classList.contains("open");
      if (was) was.remove();
      document.querySelectorAll("label.open").forEach(function (n) { n.classList.remove("open"); n.setAttribute("aria-expanded", "false"); });
      if (open) return;
      name.classList.add("open"); name.setAttribute("aria-expanded", "true");
      var box = document.createElement("div"), img = new Image(), text = document.createElement("div");
      box.className = "look"; text.className = "hint"; img.alt = name.textContent;
      text.textContent = "All the settings with pictures: " + GUIDE + "#" + slug;
      img.onerror = function () { img.remove(); text.textContent = "The picture did not load, is there a network? It is at " + GUIDE + "#" + slug; };
      img.src = PICS + slug + ".png";
      box.append(img, text); name.parentNode.after(box);
    }
    name.addEventListener("click", toggle);
    name.addEventListener("keydown", function (e) { if (e.key === "Enter" || e.key === " ") toggle(e); });
  });
  window.orca.onConfig(show);
</script>
"""


_PANEL_HTML = """
<style>
  body { font: 13px var(--orca-font, -apple-system, sans-serif); color: var(--orca-fg, #222);
         background: var(--orca-bg, #fff); margin: 0; padding: 8px 12px; }
  .top { display: flex; justify-content: space-between; gap: 12px; }
  .text { white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .pct { color: var(--orca-muted, #888); }
  .bar { height: 6px; margin-top: 7px; border-radius: 3px; background: var(--orca-border, #ddd); overflow: hidden; }
  .fill { height: 100%; width: 0; background: var(--orca-accent, #009688); transition: width .2s; }
  .done .fill { background: var(--orca-muted, #888); }
</style>
<div id="box"><div class="top"><span class="text" id="text">Even Time</span><span class="pct" id="pct"></span></div>
<div class="bar"><div class="fill" id="fill"></div></div></div>
<script>
  var timer = null;
  function show(s) {
    if (!s) return;
    document.getElementById("text").textContent = s.text || "";
    document.getElementById("pct").textContent = s.done ? "" : Math.round(100 * (s.p || 0)) + " %";
    document.getElementById("fill").style.width = (100 * (s.p || 0)) + "%";
    document.getElementById("box").className = s.done ? "done" : "";
    if (timer) { clearTimeout(timer); timer = null; }
    if (s.done) timer = setTimeout(function () { window.orca.postMessage({hide: s.run}); }, s.hold_ms || 8000);
  }
  window.orca.onMessage(show);
  window.orca.postMessage({want: "state"});
</script>
"""


class _Panel:
    """A small panel under the 3D view while Even Time works: stage and share done, then the
    result for a few seconds. Only the non-blocking calls (create_dock_panel, post, show, hide) are
    made from the slicing step: a blocking one there can deadlock Orca (the window may be waiting
    for the slicing thread)."""

    def __init__(self):
        self.h = None
        self.state = {"p": 0.0, "text": "", "done": False, "run": 0}
        self.sent = None

    def _ui(self):
        return getattr(getattr(orca, "host", None), "ui", None)

    def _on_message(self, data):            # the UI thread
        if not isinstance(data, dict) or self.h is None:
            return
        if data.get("want"):
            self.h.post(self.state)
        elif "hide" in data and data["hide"] == self.state["run"] and self.state["done"]:
            self.h.hide()

    def _on_close(self):
        self.h = None

    def start(self):
        self.state = {"p": 0.0, "text": "Even Time: starting", "done": False, "run": self.state["run"] + 1}
        self.sent = None
        ui = self._ui()
        if ui is None:
            return
        try:
            if self.h is not None and self.h.is_open():
                self.h.show()
                self.h.post(self.state)
            else:
                self.h = ui.create_dock_panel(_PANEL_HTML, title="Even Time", width=420, height=70,
                                              on_message=self._on_message, on_close=self._on_close, dock="bottom")
        except Exception:
            self.h = None

    def progress(self, p, text):
        self.state.update(p=p, text="Even Time: " + text)
        key = (int(p * 100), text)
        if self.h is not None and key != self.sent:
            self.sent = key
            try:
                self.h.post(self.state)
            except Exception:
                pass

    def finish(self, text):
        self.state.update(p=1.0, text=text, done=True)
        if self.h is not None:
            try:
                self.h.post(self.state)
            except Exception:
                pass


_PANEL = _Panel()


class _Cancelled(Exception):
    pass


def _clock(s):
    m = int(round(s / 60))
    return f"{m // 60}h{m % 60:02d}m" if m >= 60 else f"{m}m"


def _result_line(rep):
    a, b = rep["time"]
    return f"layer times differ by {rep['jump'][1]:.1f} s at most (were {rep['jump'][0]:.0f}); time {_clock(a)} -> {_clock(b)}"


class EvenTime(orca.slicing.SlicingPipelineCapabilityBase):
    def get_name(self):
        return "Even Time"

    def get_default_config(self):
        return _DEFAULTS

    def has_config_ui(self):
        return True

    def get_config_ui(self):
        return _CONFIG_UI.replace("__DEFAULTS__", json.dumps(_DEFAULTS))

    def execute(self, ctx):
        if ctx.step == orca.slicing.Step.posSlice and ctx.object is not None:
            old, sys.dont_write_bytecode = sys.dont_write_bytecode, True
            try:
                import marker_filament as mf
                said = mf.on_slice(orca, ctx, "Even Time")
                return orca.ExecutionResult.success(f"Even Time: {said}" if said else "")
            except Exception as e:                  # without the marks the part is sliced as Orca does it
                return orca.ExecutionResult.failure(orca.PluginResult.RecoverableError, f"Even Time failed: {e!r}")
            finally:
                sys.dont_write_bytecode = old
        if ctx.step != orca.slicing.Step.psGCodePostProcess or not ctx.gcode_path:
            return orca.ExecutionResult.success()
        old, sys.dont_write_bytecode = sys.dont_write_bytecode, True
        collects = gc.isenabled()
        gc.disable()                            # it walks a million live objects again and again and finds nothing
        self._last = None

        def progress(p, text):
            if ctx.cancelled():
                raise _Cancelled
            _PANEL.progress(p, text)

        try:
            es, et = _load("et_even_speed", "even_speed.py"), _load("et_core", "even_time.py")
            with open(ctx.gcode_path, "r", encoding="utf-8", errors="surrogateescape", newline="") as f:
                g = f.read()
            if et.STAMP in g[:4000]:
                return orca.ExecutionResult.skipped("Even Time: already applied")
            _PANEL.start()
            try:
                c = self.get_config() or {}
                c = json.loads(c) if isinstance(c, str) else c
                c = c if isinstance(c, dict) else {}
            except (TypeError, ValueError):
                c = {}
            try:
                import marker_filament as mf
                out, rep = et.build(g, es, c, progress, {k: m for k, (_, m) in mf.store().items()})
            except _Cancelled:
                _PANEL.finish("Even Time: slicing cancelled, nothing changed")
                return orca.ExecutionResult.skipped("Even Time: cancelled")
            except et.Needless as e:
                _PANEL.finish(f"Even Time: {e}")
                return orca.ExecutionResult.success(f"Even Time: no tower, {e}")
            except et.Unsuited as e:            # fatal: a recoverable failure is only logged
                _PANEL.finish(f"Even Time: {e}")
                return orca.ExecutionResult.failure(orca.PluginResult.FatalError, f"Even Time: {e}")
            with open(ctx.gcode_path, "w", encoding="utf-8", errors="surrogateescape", newline="") as f:
                f.write(out)
            self._last = _result_line(rep)
            _PANEL.finish("Even Time: " + self._last)
            return orca.ExecutionResult.success("Even Time: " + rep["text"])
        except Exception:
            _PANEL.finish("Even Time failed")
            return orca.ExecutionResult.failure(orca.PluginResult.FatalError,
                                                "Even Time failed:\n" + traceback.format_exc())
        finally:
            sys.dont_write_bytecode = old
            if collects:
                gc.enable()

    def on_lifecycle_event(self, event, context):
        # SlicingJobComplete comes on the UI thread: a notification is safe there (not from the step)
        ev = getattr(getattr(orca, "LifecycleEvent", None), "SlicingJobComplete", None)
        if event != ev:
            return
        line, self._last = getattr(self, "_last", None), None
        ui = getattr(getattr(orca, "host", None), "ui", None)
        if line and ui is not None and hasattr(ui, "NotificationLevel"):
            try:
                ui.push_notification(ui.NotificationLevel.RegularNotificationLevel, "Even Time: " + line)
            except Exception:
                pass


@orca.plugin
class EvenTimePackage(orca.base):
    def register_capabilities(self):
        orca.register_capability(EvenTime)
