# /// script
# requires-python = ">=3.12"
#
# [tool.orcaslicer.plugin]
# name = "Even Time"
# description = "Smooths the layer-time graph of the whole slice with a sacrificial tower: its own beside the part, or the prime tower of a multi-filament print, continued to the top. Has to be the last plugin in the list."
# author = "akaspin"
# version = "0.1.1"
# type = "slicing-pipeline"
# ///
"""Even Time (slicing pipeline, psGCodePostProcess)."""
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
_DEFAULTS = {"slope": 3.0, "level": 12.0, "max_s": 60.0, "speed_min": 5.0, "pause": True, "gap": 6.0}

_CONFIG_UI = """
<style>
  body { font: 13px var(--orca-font, -apple-system, sans-serif); color: var(--orca-fg, #222);
         background: var(--orca-bg, #fff); margin: 0; padding: 4px 8px; }
  .row { display: grid; grid-template-columns: 190px 270px 1fr; align-items: center; gap: 10px;
         padding: 7px 0; border-bottom: 1px solid var(--orca-border, #ddd); }
  label { font-weight: 600; }
  .hint { color: var(--orca-muted, #888); font-size: 12px; }
  input[type=number] { width: 96px; padding: 3px 6px; font: inherit; color: inherit;
         background: var(--orca-bg, #fff); border: 1px solid var(--orca-border, #ccc); border-radius: 4px; }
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
</style>
<div class="row"><label for="slope">Steepest change</label>
  <span><input type="number" id="slope" min="0.5" max="50" step="0.5"><span class="unit">%/mm</span></span>
  <span class="hint">how much the layer time may change per millimetre of height. Lower = a longer, softer gradient and more time added; too high = soft bands on the walls</span></div>
<div class="row"><label for="level">Level around a slow layer</label>
  <span><input type="number" id="level" min="0" max="1000" step="1"><span class="unit">mm</span></span>
  <span class="hint">a single slow layer (a bridge, a solid layer) on an even wall leaves one deep groove: the layers so far above and below it take as long as it does, the gradient begins after that; less where the part itself gets quicker</span></div>
<div class="row"><label for="max_s">Longest layer that counts</label>
  <span><input type="number" id="max_s" min="5" max="600" step="5"><span class="unit">s</span></span>
  <span class="hint">longer layers count as this long and stay visible as a line; lower = less time added next to slow layers</span></div>
<div class="row"><label for="speed_min">Slowest tower speed</label>
  <span><input type="number" id="speed_min" min="2" max="500" step="1"><span class="unit">mm/s</span></span>
  <span class="hint">short layers slow the tower down to this. The fastest speed, the shape, the filling and the place come from Orca's prime tower settings (Multimaterial), even with the prime tower off</span></div>
<div class="row"><label for="pause">Pause above the tower</label>
  <span><input type="checkbox" id="pause"></span>
  <span class="hint">where the slowest tower is not enough; off: such layers stay shorter</span></div>
<div class="row"><label for="gap">Distance to the part</label>
  <span><input type="number" id="gap" min="2" max="100" step="1"><span class="unit">mm</span></span>
  <span class="hint">only when the prime tower's own place on the plate is taken: how far beside the part the tower stands then</span></div>
<div class="bar">
  <button id="restore">Restore defaults</button>
  <button id="save" class="main" disabled>Save</button>
</div>
<script>
  var DEF = __DEFAULTS__;
  var $ = function (id) { return document.getElementById(id); };
  var KEYS = Object.keys(DEF), saved = {};
  function read() {
    var c = {};
    KEYS.forEach(function (k) {
      if (typeof DEF[k] === "boolean") { c[k] = $(k).checked; return; }
      var v = parseFloat($(k).value), e = $(k);
      c[k] = isFinite(v) ? Math.min(+e.max, Math.max(+e.min, v)) : DEF[k];
    });
    return c;
  }
  function refresh() {
    var ctx = window.orca.getContext() || {}, ro = ctx.readOnly === true;
    KEYS.forEach(function (k) { $(k).disabled = ro; });
    $("save").disabled = ro || JSON.stringify(read()) === JSON.stringify(saved);
    $("restore").disabled = ro || (ctx.scope === "preset" && !ctx.hasPresetOverride);
  }
  function show(cfg) {
    var c = Object.assign({}, DEF, cfg || {});
    KEYS.forEach(function (k) { if (typeof DEF[k] === "boolean") $(k).checked = c[k] !== false; else $(k).value = c[k]; });
    saved = read();
    refresh();
  }
  KEYS.forEach(function (k) { $(k).addEventListener("input", refresh); $(k).addEventListener("change", refresh); });
  $("save").addEventListener("click", function () { window.orca.saveConfig(read()); });
  $("restore").addEventListener("click", function () { window.orca.restoreDefaults(); });
  window.orca.onConfig(show);
</script>
"""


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
        if ctx.step != orca.slicing.Step.psGCodePostProcess or not ctx.gcode_path:
            return orca.ExecutionResult.success()
        old, sys.dont_write_bytecode = sys.dont_write_bytecode, True
        try:
            es, et = _load("et_even_speed", "even_speed.py"), _load("et_core", "even_time.py")
            with open(ctx.gcode_path, "r", encoding="utf-8", errors="surrogateescape", newline="") as f:
                g = f.read()
            if et.STAMP in g[:4000]:
                return orca.ExecutionResult.skipped("Even Time: already applied")
            try:
                c = self.get_config() or {}
                c = json.loads(c) if isinstance(c, str) else c
                c = c if isinstance(c, dict) else {}
            except (TypeError, ValueError):
                c = {}
            try:
                out, rep = et.build(g, es, c)
            except et.Needless as e:
                return orca.ExecutionResult.success(f"Even Time: no tower, {e}")
            except et.Unsuited as e:            # fatal: a recoverable failure is only logged
                return orca.ExecutionResult.failure(orca.PluginResult.FatalError, f"Even Time: {e}")
            with open(ctx.gcode_path, "w", encoding="utf-8", errors="surrogateescape", newline="") as f:
                f.write(out)
            return orca.ExecutionResult.success("Even Time: " + rep["text"])
        except Exception:
            return orca.ExecutionResult.failure(orca.PluginResult.FatalError,
                                                "Even Time failed:\n" + traceback.format_exc())
        finally:
            sys.dont_write_bytecode = old


@orca.plugin
class EvenTimePackage(orca.base):
    def register_capabilities(self):
        orca.register_capability(EvenTime)
