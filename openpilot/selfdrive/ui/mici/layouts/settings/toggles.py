from openpilot.cereal import log

from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl, BigMultiParamToggle
from openpilot.system.ui.lib.application import gui_app
from openpilot.selfdrive.ui.layouts.settings.common import restart_needed_callback
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.selfdrive.controls.lib.stock_e2e import (
  STOCK_E2E_LONGITUDINAL_PARAM,
  STOCK_E2E_PERSONALITY_MAX,
  can_toggle_stock_e2e_longitudinal,
  has_stock_e2e_longitudinal_support,
  normalize_stock_e2e_personality_int,
)

PERSONALITY_TO_INT = log.LongitudinalPersonality.schema.enumerants


class TogglesLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()

    self._personality_options_4 = ["aggressive", "standard", "relaxed", "moreRelaxed"]
    self._personality_options_3 = self._personality_options_4[:STOCK_E2E_PERSONALITY_MAX]
    self._personality_toggle = BigMultiParamToggle("driving personality", "LongitudinalPersonality", list(self._personality_options_4))
    self._stock_e2e_btn = BigParamControl("stock 1.0 e2e long", STOCK_E2E_LONGITUDINAL_PARAM, toggle_callback=self._on_stock_e2e_toggle)
    self._experimental_btn = BigParamControl("experimental mode", "ExperimentalMode")
    is_metric_toggle = BigParamControl("use metric units", "IsMetric")
    ldw_toggle = BigParamControl("lane departure warnings", "IsLdwEnabled")
    always_on_dm_toggle = BigParamControl("always-on driver monitor", "AlwaysOnDM")
    record_front = BigParamControl("record & upload driver camera", "RecordFront", toggle_callback=restart_needed_callback)
    record_mic = BigParamControl("record & upload mic audio", "RecordAudio", toggle_callback=restart_needed_callback)
    enable_openpilot = BigParamControl("enable openpilot", "OpenpilotEnabledToggle", toggle_callback=restart_needed_callback)

    self._scroller.add_widgets([
      self._personality_toggle,
      self._stock_e2e_btn,
      self._experimental_btn,
      is_metric_toggle,
      ldw_toggle,
      always_on_dm_toggle,
      record_front,
      record_mic,
      enable_openpilot,
    ])

    # Toggle lists
    self._refresh_toggles = (
      (STOCK_E2E_LONGITUDINAL_PARAM, self._stock_e2e_btn),
      ("ExperimentalMode", self._experimental_btn),
      ("IsMetric", is_metric_toggle),
      ("IsLdwEnabled", ldw_toggle),
      ("AlwaysOnDM", always_on_dm_toggle),
      ("RecordFront", record_front),
      ("RecordAudio", record_mic),
      ("OpenpilotEnabledToggle", enable_openpilot),
    )

    enable_openpilot.set_enabled(lambda: not ui_state.engaged)
    self._stock_e2e_btn.set_enabled(lambda: can_toggle_stock_e2e_longitudinal(ui_state))
    record_front.set_enabled(False if ui_state.params.get_bool("RecordFrontLock") else (lambda: not ui_state.engaged))
    record_mic.set_enabled(lambda: not ui_state.engaged)

    if ui_state.params.get_bool("ShowDebugInfo"):
      gui_app.set_show_touches(True)
      gui_app.set_show_fps(True)

    ui_state.add_engaged_transition_callback(self._update_toggles)

  def _sync_personality_ui(self, stock_e2e_on: bool):
    options = self._personality_options_3 if stock_e2e_on else self._personality_options_4
    self._personality_toggle._options = list(options)
    current = ui_state.params.get("LongitudinalPersonality", return_default=True)
    idx = normalize_stock_e2e_personality_int(current) if stock_e2e_on else int(current or 0)
    idx = max(0, min(idx, len(self._personality_toggle._options) - 1))
    self._personality_toggle.set_value(self._personality_toggle._options[idx])

  def _update_state(self):
    super()._update_state()

    if ui_state.sm.updated["selfdriveState"]:
      personality = PERSONALITY_TO_INT[ui_state.sm["selfdriveState"].personality]
      idx = max(0, min(personality, len(self._personality_toggle._options) - 1))
      if personality != ui_state.personality and ui_state.started:
        self._personality_toggle.set_value(self._personality_toggle._options[idx])
      ui_state.personality = personality

  def show_event(self):
    super().show_event()
    self._update_toggles()

  def _update_toggles(self):
    ui_state.update_params()

    # CP gating for experimental mode
    if ui_state.CP is not None:
      has_long = has_stock_e2e_longitudinal_support(ui_state.CP, ui_state.has_longitudinal_control)
      stock_e2e_on = ui_state.params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM) and has_long
      if has_long:
        self._stock_e2e_btn.set_visible(True)
        self._experimental_btn.set_visible(not stock_e2e_on)
        self._personality_toggle.set_visible(True)
      else:
        # no long for now
        self._stock_e2e_btn.set_visible(False)
        self._experimental_btn.set_visible(False)
        self._experimental_btn.set_checked(False)
        #self._personality_toggle.set_visible(False)
        ui_state.params.remove("ExperimentalMode")
    else:
      stock_e2e_on = ui_state.params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM)

    self._sync_personality_ui(stock_e2e_on)

    # Refresh toggles from params to mirror external changes
    for key, item in self._refresh_toggles:
      item.set_checked(ui_state.params.get_bool(key))

  def _on_stock_e2e_toggle(self, state: bool):
    if not can_toggle_stock_e2e_longitudinal(ui_state):
      prev = ui_state.params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM)
      self._stock_e2e_btn.set_checked(prev)
      return

    # BigParamControl은 콜백 실행 후 put_bool(self._checked)를 호출하므로,
    # _update_toggles()가 이전 값을 덮어쓰지 않도록 여기서 먼저 저장한다.
    ui_state.params.put_bool(STOCK_E2E_LONGITUDINAL_PARAM, state)
    if state:
      current = ui_state.params.get("LongitudinalPersonality", return_default=True)
      clamped = normalize_stock_e2e_personality_int(current)
      if clamped != current:
        ui_state.params.put("LongitudinalPersonality", clamped)
    self._update_toggles()
    restart_needed_callback(state)
