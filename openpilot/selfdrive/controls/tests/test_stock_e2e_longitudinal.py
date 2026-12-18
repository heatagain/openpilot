"""오픈파일럿 1.0 순정 E2E 종방향 모드 + 상시 횡방향/소프트홀드/오토크루즈 통합 단위 테스트."""
import ast
from pathlib import Path
import sys
import time
from types import ModuleType, SimpleNamespace

import numpy as np
import pytest


class FakeParams:
  def __init__(self, initial=None):
    self.data = dict(initial or {})
    self.writes = []

  def get(self, key, return_default=False):
    return self.data.get(key)

  def get_bool(self, key):
    return bool(self.data.get(key, False))

  def get_int(self, key):
    return int(self.data.get(key, 0))

  def get_float(self, key):
    return float(self.data.get(key, 0.0))

  def put(self, key, value):
    self.data[key] = value
    self.writes.append((key, value))

  def put_int(self, key, value):
    self.put(key, int(value))

  def put_int_nonblocking(self, key, value):
    self.put(key, int(value))

  def put_bool(self, key, value):
    self.put(key, bool(value))

  def put_bool_nonblocking(self, key, value):
    self.put(key, bool(value))


def _install_desktop_shims():
  if sys.platform != "win32":
    return
  if "setproctitle" not in sys.modules:
    spt = ModuleType("setproctitle")
    spt.getproctitle = lambda: "pytest"
    spt.setproctitle = lambda _name: None
    sys.modules["setproctitle"] = spt
  if "openpilot.system.hardware" not in sys.modules:
    hw = ModuleType("openpilot.system.hardware")
    hw.PC = True
    hw.TICI = False
    hw.HARDWARE = SimpleNamespace(get_device_type=lambda: "pc")
    sys.modules["openpilot.system.hardware"] = hw
  if "openpilot.common.params" not in sys.modules:
    params_mod = ModuleType("openpilot.common.params")
    params_mod.Params = FakeParams
    params_mod.UnknownKeyName = KeyError
    sys.modules["openpilot.common.params"] = params_mod
  try:
    import zmq  # noqa: F401
  except ModuleNotFoundError:
    if "openpilot.common.swaglog" not in sys.modules:
      swag = ModuleType("openpilot.common.swaglog")
      swag.cloudlog = SimpleNamespace(
        debug=lambda *a, **kw: None,
        info=lambda *a, **kw: None,
        warning=lambda *a, **kw: None,
        error=lambda *a, **kw: None,
        exception=lambda *a, **kw: None,
        event=lambda *a, **kw: None,
      )
      sys.modules["openpilot.common.swaglog"] = swag
  try:
    import msgq  # noqa: F401
  except ModuleNotFoundError:
    if "msgq" not in sys.modules:
      msgq_pkg = ModuleType("msgq")
      vipc_mod = ModuleType("msgq.visionipc")
      vipc_mod.VisionIpcClient = object
      vipc_mod.VisionStreamType = SimpleNamespace()
      vipc_mod.VisionBuf = object
      msgq_pkg.visionipc = vipc_mod
      sys.modules["msgq"] = msgq_pkg
      sys.modules["msgq.visionipc"] = vipc_mod
    if "openpilot.cereal.messaging" not in sys.modules:
      msg_mod = ModuleType("openpilot.cereal.messaging")
      msg_mod.PubMaster = object
      msg_mod.SubMaster = object
      msg_mod.new_message = lambda *a, **kw: SimpleNamespace()
      msg_mod.log_from_bytes = lambda *a, **kw: SimpleNamespace()
      sys.modules["openpilot.cereal.messaging"] = msg_mod
  try:
    import Crypto.Hash  # noqa: F401
  except ModuleNotFoundError:
    if "Crypto" not in sys.modules:
      crypto_pkg = ModuleType("Crypto")
      crypto_hash = ModuleType("Crypto.Hash")
      crypto_cipher = ModuleType("Crypto.Cipher")
      crypto_hash.CMAC = object
      crypto_cipher.AES = object
      crypto_pkg.Hash = crypto_hash
      crypto_pkg.Cipher = crypto_cipher
      sys.modules["Crypto"] = crypto_pkg
      sys.modules["Crypto.Hash"] = crypto_hash
      sys.modules["Crypto.Cipher"] = crypto_cipher


_install_desktop_shims()

from openpilot.cereal import car, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost, get_accel_boost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed, MAX_ACCEL_OFFSET, MAX_OFFSET_JERK
from openpilot.selfdrive.controls.lib.drive_helpers import get_accel_from_plan_stock, should_stop
from openpilot.selfdrive.controls.lib.stock_e2e import (
  STOCK_ACCEL_MAX,
  STOCK_ACCEL_MIN,
  STOCK_E2E_LONGITUDINAL_PARAM,
  STOCK_E2E_PERSONALITY_MAX,
  can_toggle_stock_e2e_longitudinal,
  has_stock_e2e_longitudinal_support,
  is_stock_e2e_longitudinal,
  normalize_stock_e2e_personality,
  normalize_stock_e2e_personality_int,
)
from openpilot.selfdrive.modeld.constants import ModelConstants, Plan


class FakeAcadosSolver:
  """Linux 전용 Acados Cython 솔버 대체용 경량 모의 솔버."""
  def __init__(self, *args, **kwargs):
    self.reset()
    self.fixed_a = 1.5

  def reset(self):
    self.W = {}
    self.Zl = {}
    self.yref = {}
    self.p = {}
    self.x = {}
    self.lbx = None
    self.ubx = None
    self.solved = 0

  def options_set(self, field, value):
    # 실제 기기용 comma_deps_acados 0.2.2 Cython 허용 목록과 동일하게 검증
    allowed = {
      "print_level", "rti_phase", "initialize_t_slacks", "qp_warm_start",
      "line_search_use_sufficient_descent", "full_step_dual", "globalization_use_SOC", "warm_start_first_qp",
      "step_length", "tol_eq", "tol_stat", "tol_ineq", "tol_comp", "alpha_min", "alpha_reduction",
      "eps_sufficient_descent", "qp_tol_stat", "qp_tol_eq", "qp_tol_ineq", "qp_tol_comp", "qp_tau_min", "qp_mu0",
      "globalization",
    }
    if field not in allowed:
      raise Exception(f"AcadosOcpSolverCython.options_set() does not support field {field}.")

  def cost_set(self, i, field, value):
    if field == "W":
      self.W[i] = np.array(value, copy=True)
    elif field == "Zl":
      self.Zl[i] = np.array(value, copy=True)
    elif field == "yref":
      self.yref[i] = np.array(value, copy=True)

  def set(self, i, field, value):
    if field == "yref":
      self.yref[i] = np.array(value, copy=True)
    elif field == "p":
      self.p[i] = np.array(value, copy=True)
    elif field == "x":
      self.x[i] = np.array(value, copy=True)

  def constraints_set(self, i, field, value):
    if field == "lbx":
      self.lbx = np.array(value, copy=True)
    elif field == "ubx":
      self.ubx = np.array(value, copy=True)

  def solve(self):
    self.solved += 1
    return 0

  def get_stats(self, _name):
    return [0.001]

  def get(self, i, field):
    if field == "x":
      v0 = float(self.lbx[1]) if self.lbx is not None else 0.0
      a = float(self.fixed_a)
      t = float(i) * 0.2
      v = max(0.0, v0 + a * t)
      x = v0 * t + 0.5 * a * t * t
      return np.array([x, v, a])
    return np.array([float(getattr(self, "fixed_j", 0.0))])


def _install_fake_acados(monkeypatch):
  mod_name = "openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.c_generated_code.acados_ocp_solver_pyx"
  if mod_name not in sys.modules:
    fake_mod = ModuleType(mod_name)
    fake_mod.AcadosOcpSolverCython = FakeAcadosSolver
    monkeypatch.setitem(sys.modules, mod_name, fake_mod)
  if "casadi" not in sys.modules:
    casadi_mod = ModuleType("casadi")
    casadi_mod.SX = object
    casadi_mod.vertcat = lambda *a: a
    monkeypatch.setitem(sys.modules, "casadi", casadi_mod)


# ---------------------------------------------------------------------------
# 1. 공용 헬퍼 & Personality 정규화
# ---------------------------------------------------------------------------

def test_stock_e2e_helper_gates_on_openpilot_long():
  cp_long = SimpleNamespace(openpilotLongitudinalControl=True)
  cp_stock_acc = SimpleNamespace(openpilotLongitudinalControl=False)
  params_on = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True})
  params_off = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: False})

  assert is_stock_e2e_longitudinal(params_on, cp_long) is True
  assert is_stock_e2e_longitudinal(params_off, cp_long) is False
  assert is_stock_e2e_longitudinal(params_on, cp_stock_acc) is False
  assert is_stock_e2e_longitudinal(SimpleNamespace(), cp_long) is False


def test_personality_normalization_clamps_more_relaxed():
  assert normalize_stock_e2e_personality_int(0) == 0
  assert normalize_stock_e2e_personality_int(1) == 1
  assert normalize_stock_e2e_personality_int(2) == 2
  assert normalize_stock_e2e_personality_int(3) == 2
  assert normalize_stock_e2e_personality(log.LongitudinalPersonality.moreRelaxed) == log.LongitudinalPersonality.relaxed
  assert get_accel_boost(log.LongitudinalPersonality.moreRelaxed) == (0.0, 0.0)


# ---------------------------------------------------------------------------
# 2. AccelBoost & CurveSpeed (순정 1.0 정확도 검증)
# ---------------------------------------------------------------------------

def test_accel_boost_personality_and_instant_drop_on_slowdown():
  def make_sm(v_ego, plan_end_x, personality):
    return {
      "selfdriveState": SimpleNamespace(personality=personality),
      "carState": SimpleNamespace(vEgo=v_ego),
      "modelV2": SimpleNamespace(position=SimpleNamespace(x=[0.0, plan_end_x], t=[0.0, 10.0])),
    }

  ab_std = AccelBoost(dt=DT_MDL)
  ab_agg = AccelBoost(dt=DT_MDL)
  ab_rel = AccelBoost(dt=DT_MDL)

  # 전방이 열린 상태(평균 계획 속도 15 m/s vs 현재 10 m/s -> plan_ahead = +5 m/s -> gate=1.0)
  sm_std = make_sm(10.0, 150.0, log.LongitudinalPersonality.standard)
  sm_agg = make_sm(10.0, 150.0, log.LongitudinalPersonality.aggressive)
  sm_rel = make_sm(10.0, 150.0, log.LongitudinalPersonality.moreRelaxed)
  for _ in range(80):
    out_std = ab_std.update(sm_std, 1.0, 0.0)
    out_agg = ab_agg.update(sm_agg, 1.0, 0.0)
    out_rel = ab_rel.update(sm_rel, 1.0, 0.0)

  assert out_rel == pytest.approx(1.0, abs=1e-6)
  assert out_std == pytest.approx(1.0 + 0.1 + 0.15, abs=0.02)
  assert out_agg == pytest.approx(1.0 + 0.2 + 0.30, abs=0.02)

  # 코너 감속 오프셋이 걸리면 즉시 부스트 해제
  out_curve = ab_agg.update(sm_agg, 1.0, -0.1)
  assert out_curve == pytest.approx(1.0, abs=1e-6)
  assert ab_agg.bias_filter.x == pytest.approx(0.0, abs=1e-6)

  # 제동 중에는 gas_boost가 적용되지 않고, 감속 계획(plan_ahead < -0.5) 시 bias가 즉시 떨어짐
  sm_slow = make_sm(10.0, 80.0, log.LongitudinalPersonality.standard)
  for _ in range(20):
    out_slow = ab_std.update(sm_slow, -0.5, 0.0)
  assert out_slow == pytest.approx(-0.5, abs=1e-6)
  assert ab_std.bias_filter.x == pytest.approx(0.0, abs=1e-6)


def test_curve_speed_lookahead_and_ramp():
  cs = CurveSpeed(dt=DT_MDL)
  # t=2.0s에서 v=20, yaw_rate=0.16 -> lat_accel=3.2 >= 2.8 (roll=0)
  sharp_model = SimpleNamespace(
    position=SimpleNamespace(t=[0.0, 2.0, 7.0]),
    velocity=SimpleNamespace(x=[20.0, 20.0, 20.0]),
    orientationRate=SimpleNamespace(z=[0.0, 0.16, 0.0]),
  )
  offset1 = cs.update(sharp_model, roll=0.0)
  assert offset1 == pytest.approx(-MAX_OFFSET_JERK * DT_MDL)

  for _ in range(40):
    offset_full = cs.update(sharp_model, roll=0.0)
  assert offset_full == pytest.approx(-MAX_ACCEL_OFFSET)

  # 6초 이후 커브는 무시되고 0으로 복귀
  far_model = SimpleNamespace(
    position=SimpleNamespace(t=[0.0, 2.0, 6.5]),
    velocity=SimpleNamespace(x=[20.0, 20.0, 20.0]),
    orientationRate=SimpleNamespace(z=[0.0, 0.01, 0.25]),
  )
  for _ in range(40):
    offset_clear = cs.update(far_model, roll=0.0)
  assert offset_clear == pytest.approx(0.0)


# ---------------------------------------------------------------------------
# 3. drive_helpers & modeld action should_stop 검증
# ---------------------------------------------------------------------------

def test_stock_should_stop_and_min_stable_delay():
  assert should_stop(0.2, 0.05) is True
  assert should_stop(0.2, 0.2) is False
  assert should_stop(0.5, -1.0) is False

  t_idxs = np.array([0.0, 0.1, 0.3, 1.0])
  speeds = np.array([10.0, 10.0, 10.3, 11.0])
  accels = np.array([1.0, 1.0, 1.0, 1.0])
  # action_t=0.1 < 0.3 -> MIN_STABLE_DELAY 보간으로 안정적 계산
  assert get_accel_from_plan_stock(speeds, accels, t_idxs, action_t=0.1) == pytest.approx(1.0)


# ---------------------------------------------------------------------------
# 4. LongitudinalMpc 순정 1.0 리드 융합 & 가중치 검증
# ---------------------------------------------------------------------------

def test_long_mpc_stock_e2e_lead_fusion_and_fallback(monkeypatch):
  _install_fake_acados(monkeypatch)
  import openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc as lmpc_mod

  mpc = lmpc_mod.LongitudinalMpc(dt=DT_MDL)
  mpc.set_weights_stock_e2e(prev_accel_constraint=True, personality=log.LongitudinalPersonality.moreRelaxed)
  assert mpc.mode == "stock_e2e"
  assert mpc.solver.W[0][0, 0] == pytest.approx(lmpc_mod.STOCK_X_EGO_OBSTACLE_COST)
  assert mpc.solver.W[0][5, 5] == pytest.approx(lmpc_mod.STOCK_J_EGO_COST)

  # aggressive는 jerk_factor=0.5
  mpc.set_weights_stock_e2e(prev_accel_constraint=True, personality=log.LongitudinalPersonality.aggressive)
  assert mpc.solver.W[0][4, 4] == pytest.approx(lmpc_mod.A_CHANGE_COST * 0.5)
  assert mpc.solver.W[0][5, 5] == pytest.approx(lmpc_mod.STOCK_J_EGO_COST * 0.5)

  # 모델+레이더 리드 융합: 여유 거리에서는 모델의 감속 예측이 반영됨
  mpc.set_cur_state(20.0, 0.0)
  radar_lead = SimpleNamespace(status=True, dRel=50.0, vLead=20.0, aLeadK=0.0, aLeadTau=1.5, modelProb=0.95)
  model_lead_braking = SimpleNamespace(a=[-2.0] * len(ModelConstants.LEAD_T_IDXS))
  xv_fused, _ = mpc.process_lead_stock(model_lead_braking, radar_lead)
  xv_radar, _ = mpc.process_lead_stock(None, radar_lead)
  assert xv_fused[-1, 0] < xv_radar[-1, 0]

  # update_stock_e2e가 PARAM_DIM=8 솔버에 순정 상수(-3.5, 2.0, 0.75, 2.5, 6.0)를 정확히 전달
  lead_empty = SimpleNamespace(status=False, dRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.5, modelProb=0.0)
  radar_state = SimpleNamespace(leadOne=radar_lead, leadTwo=lead_empty)
  model_v2 = SimpleNamespace(leadsV3=[model_lead_braking, SimpleNamespace(a=[-5.0] * len(ModelConstants.LEAD_T_IDXS))])
  mpc.update_stock_e2e(model_v2, radar_state, personality=log.LongitudinalPersonality.moreRelaxed)
  assert mpc.params[0, 0] == pytest.approx(STOCK_ACCEL_MIN)
  assert mpc.params[0, 1] == pytest.approx(STOCK_ACCEL_MAX)
  assert mpc.params[0, 4] == pytest.approx(1.45)  # moreRelaxed -> relaxed 1.45
  assert mpc.params[0, 5] == pytest.approx(0.75)
  assert mpc.params[0, 6] == pytest.approx(2.5)
  assert mpc.params[0, 7] == pytest.approx(6.0)
  assert mpc.source == "lead0"

  # 단일 솔버 공존: gen_long_ocp의 컴파일 상한은 기존 carrot-wip(10) 유지, 미지원 options_set 호출 없음
  lmpc_src = Path(lmpc_mod.__file__).read_text(encoding="utf-8")
  assert "ocp.solver_options.qp_solver_iter_max = 10" in lmpc_src
  assert "qp_iter_max" not in lmpc_src.replace("# 기기용 acados 0.2.2 Cython(options_set)은 qp_iter_max 런타임 변경을 지원하지 않으므로,", "")

  # leadTwo는 당근 보쉬 cut-in 후보이므로 leadsV3[1].a와 융합하지 않고 레이더 궤적만 사용
  mpc.set_weights_stock_e2e(prev_accel_constraint=True)
  radar_lead2_steady = SimpleNamespace(status=True, dRel=50.0, vLead=20.0, aLeadK=0.0, aLeadTau=1.5, modelProb=0.95)
  radar_state_lead2 = SimpleNamespace(leadOne=lead_empty, leadTwo=radar_lead2_steady)
  model_v2_fake_lead2_brake = SimpleNamespace(leadsV3=[
    SimpleNamespace(a=[0.0] * len(ModelConstants.LEAD_T_IDXS)),
    SimpleNamespace(a=[-6.0] * len(ModelConstants.LEAD_T_IDXS)),
  ])
  mpc.update_stock_e2e(model_v2_fake_lead2_brake, radar_state_lead2)
  obs_from_lead2 = mpc.params[-1, 2]
  xv_radar_only, _ = mpc.process_lead_stock(None, radar_lead2_steady)
  expected_obs = xv_radar_only[-1, 0] + lmpc_mod.get_stopped_equivalence_factor_stock(xv_radar_only[-1, 1])
  assert obs_from_lead2 == pytest.approx(expected_obs)

  # 솔버 오류(solution_status != 0)로 reset()이 호출돼도 stock_e2e 모드에서 NotImplementedError 없이 복구
  monkeypatch.setattr(mpc.solver, "solve", lambda: 4)
  mpc.update_stock_e2e(model_v2, radar_state, personality=log.LongitudinalPersonality.standard)
  assert mpc.mode == "stock_e2e"
  assert mpc.solution_status == 0


# ---------------------------------------------------------------------------
# 5. LongitudinalPlanner 순정 1.0 E2E (B안 + 3후보 결합 + 소프트홀드 잠금)
# ---------------------------------------------------------------------------

def test_longitudinal_planner_stock_e2e_b_option_and_softhold(monkeypatch):
  _install_fake_acados(monkeypatch)
  import openpilot.selfdrive.controls.lib.longitudinal_planner as lp_mod

  fake_params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True})
  monkeypatch.setattr(lp_mod, "Params", lambda: fake_params)

  cp = SimpleNamespace(
    brand="hyundai",
    flags=0,
    openpilotLongitudinalControl=True,
    longitudinalActuatorDelay=0.5,
  )
  planner = lp_mod.LongitudinalPlanner(cp, init_v=20.0, init_a=0.0, dt=DT_MDL)
  assert planner.stock_e2e_longitudinal is True

  now = time.monotonic()

  class FakeSM(dict):
    def __init__(self, data):
      super().__init__(data)
      self.seen = {k: True for k in data}
      self.alive = {k: True for k in data}
      self.valid = {k: True for k in data}
      self.recv_time = {k: now for k in data}

  def make_sm(*, v_ego=20.0, v_cruise=100.0, navi_speed=250.0, e2e_a=0.5, e2e_stop=False,
              mpc_a=1.5, soft_hold=0, long_off=False, atc_dist=0):
    planner.mpc.solver.fixed_a = mpc_a
    lead_none = SimpleNamespace(status=False, dRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.5, modelProb=0.0)
    return FakeSM({
      "carState": SimpleNamespace(
        vEgo=v_ego, aEgo=0.0, vCruise=v_cruise, vCluRatio=1.0,
        standstill=(v_ego < 0.1), softHoldActive=soft_hold, gasPressed=False,
      ),
      "selfdriveState": SimpleNamespace(
        enabled=not long_off, personality=log.LongitudinalPersonality.standard, experimentalMode=True,
      ),
      "controlsState": SimpleNamespace(
        longControlState=lp_mod.LongCtrlState.off if long_off else lp_mod.LongCtrlState.pid,
        forceDecel=False,
      ),
      "liveParameters": SimpleNamespace(roll=0.0),
      "radarState": SimpleNamespace(leadOne=lead_none, leadTwo=lead_none),
      "modelV2": SimpleNamespace(
        position=SimpleNamespace(x=[0.0, 200.0], t=[0.0, 10.0]),
        velocity=SimpleNamespace(x=[v_ego, v_ego]),
        orientationRate=SimpleNamespace(z=[0.0, 0.0]),
        leadsV3=[SimpleNamespace(a=[0.0] * len(ModelConstants.LEAD_T_IDXS)) for _ in range(2)],
        action=SimpleNamespace(desiredAcceleration=e2e_a, shouldStop=e2e_stop, desiredVelocity=v_ego),
      ),
      "carrotMan": SimpleNamespace(
        desiredSpeed=navi_speed, activeCarrot=2 if atc_dist > 0 else 0,
        xDistToTurn=atc_dist, atcType="turn right" if atc_dist > 0 else "",
      ),
    })

  carrot = SimpleNamespace(
    events=[], soft_hold_active=0, atc_active=False,
    xState=SimpleNamespace(name="e2eCruise"), trafficState=SimpleNamespace(name="off"),
  )
  # xState/trafficState enum 대체
  from openpilot.selfdrive.carrot.carrot_functions import TrafficState, XState
  carrot.xState = XState.cruise
  carrot.trafficState = TrafficState.off

  # 1) E2E가 가장 낮으면 E2E 채택 (리드 없음 -> e2eCruise)
  planner.update(make_sm(v_ego=20.0, v_cruise=100.0, navi_speed=250.0, e2e_a=-0.4, mpc_a=1.5), carrot)
  assert planner.mpc.source == "e2e"
  assert planner.output_a_target < 0.0
  assert carrot.xState == XState.e2eCruise

  # 2) B안: 과속카메라/내비 상한(60 km/h)이 현재 속도(72 km/h)보다 낮으면 크루즈 상한 감속 적용 -> xState=cruise
  planner.update(make_sm(v_ego=20.0, v_cruise=100.0, navi_speed=60.0, e2e_a=1.2, mpc_a=1.5, atc_dist=50), carrot)
  assert planner.v_cruise_kph == pytest.approx(60.0)
  assert planner.mpc.source == "cruise"
  assert planner.output_a_target < 0.0
  assert carrot.xState == XState.cruise
  assert carrot.atc_active is True  # LateralPlanner 호환 유지

  # 2-b) 선행차가 존재하더라도 E2E가 실제 개입(source='e2e')하면 xState=e2eCruise(녹색),
  #      리드 MPC가 제어(source='lead0')하면 xState=lead(흰색)로 구분 표시
  sm_lead = make_sm(v_ego=10.0, v_cruise=100.0, navi_speed=250.0, e2e_a=-1.6, e2e_stop=True, mpc_a=0.5)
  sm_lead["radarState"].leadOne.status = True
  planner.mpc.solver.fixed_j = 2.5  # 리드 MPC가 0 복귀 양(+) jerk를 내는 상황(seg4 재현)
  planner.update(sm_lead, carrot)
  planner.mpc.solver.fixed_j = 0.0
  assert planner.mpc.source == "e2e"
  assert carrot.xState == XState.e2eCruise
  assert planner.output_j_target_now < 0.0  # 리드 MPC의 +2.5가 아닌 실제 감속 미분 반영

  sm_lead_mpc = make_sm(v_ego=10.0, v_cruise=100.0, navi_speed=250.0, e2e_a=0.8, e2e_stop=False, mpc_a=-1.0)
  sm_lead_mpc["radarState"].leadOne.status = True
  sm_lead_mpc["radarState"].leadOne.dRel = 15.0
  sm_lead_mpc["radarState"].leadOne.vLead = 5.0
  planner.update(sm_lead_mpc, carrot)
  assert planner.mpc.source in ("lead0", "lead1")
  assert carrot.xState == XState.lead

  # 2-c) 리드 없는 주행 중 shouldStop=True는 e2eStopped(5)가 아니며, 실제 정차(standstill)일 때만 5
  sm_moving_stop = make_sm(v_ego=3.0, v_cruise=60.0, navi_speed=250.0, e2e_a=-1.2, e2e_stop=True, mpc_a=1.5)
  planner.update(sm_moving_stop, carrot)
  assert carrot.xState != XState.e2eStopped
  sm_standstill_stop = make_sm(v_ego=0.0, v_cruise=60.0, navi_speed=250.0, e2e_a=-1.2, e2e_stop=True, mpc_a=1.5)
  sm_standstill_stop["carState"].standstill = True
  planner.update(sm_standstill_stop, carrot)
  assert carrot.xState == XState.e2eStopped

  # 3) 소프트홀드 중에는 E2E가 강하게 출발하려 해도 shouldStop=True, aTarget <= 0.0으로 잠금
  planner.update(make_sm(v_ego=0.0, v_cruise=60.0, navi_speed=250.0, e2e_a=1.5, e2e_stop=False, mpc_a=1.5, soft_hold=2), carrot)
  assert planner.output_should_stop is True
  assert planner.output_a_target <= 0.0
  assert carrot.xState == XState.e2eStopped

  # 4) 순정 1.0 가속 상한(STOCK_ACCEL_MAX=2.0) 준수: aggressive+AccelBoost라도 2.0 초과 금지
  sm_boost = make_sm(v_ego=10.0, v_cruise=120.0, navi_speed=250.0, e2e_a=2.3, e2e_stop=False, mpc_a=2.5, soft_hold=0)
  sm_boost["selfdriveState"].personality = log.LongitudinalPersonality.aggressive
  planner.update(sm_boost, carrot)
  assert planner.output_a_target <= STOCK_ACCEL_MAX + 1e-6


# ---------------------------------------------------------------------------
# 6. LongControl 순정 가속도 패스스루 + 소프트홀드 & 현대차 Jerk 검증
# ---------------------------------------------------------------------------

def test_longcontrol_stock_e2e_passthrough_and_softhold(monkeypatch):
  import openpilot.selfdrive.controls.lib.longcontrol as lc_mod

  fake_params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True, "StoppingAccel": -50.0})
  monkeypatch.setattr(lc_mod, "Params", lambda: fake_params)

  cp = SimpleNamespace(
    brand="hyundai",
    flags=0,
    openpilotLongitudinalControl=True,
    longitudinalTuning=SimpleNamespace(kpBP=[0.0], kpV=[1.0], kiBP=[0.0], kiV=[0.0], kf=1.0),
    startingState=False,
    vEgoStarting=0.1,
    stopAccel=-2.0,
    stoppingDecelRate=0.8,
  )
  loc = lc_mod.LongControl(cp)
  assert loc.stock_e2e_longitudinal is True
  assert loc.pid._k_p[1] == [0.0]
  assert loc.pid._k_i[1] == [0.0]

  # vTargetNow가 현재 속도와 크게 달라도 속도 PID가 개입하지 않고 aTarget을 그대로 패스스루
  cs = SimpleNamespace(
    vEgo=15.0, aEgo=0.2, brakePressed=False, gasPressed=False,
    softHoldActive=0, carrotCruise=0, vCruise=80.0,
    cruiseState=SimpleNamespace(standstill=False),
  )
  plan = SimpleNamespace(
    aTarget=-0.75, vTargetNow=0.0, jTargetNow=0.0, shouldStop=False,
    longitudinalPlanSource="e2e", fcw=False, cruiseTarget=80.0,
    cruiseCoastingTarget=0.0, cruiseCoastingPercent=0,
  )
  radar = SimpleNamespace(leadOne=SimpleNamespace(status=False, dRel=0.0))

  accel, a_target, _ = loc.update(True, cs, plan, [-3.5, 2.0], 0.01, radar)
  assert loc.long_control_state == lc_mod.LongCtrlState.pid
  assert accel == pytest.approx(-0.75)
  assert a_target == pytest.approx(-0.75)

  # stopping 진입 시 순정 1.0 램프(-1.0 m/s^2/s)
  plan.shouldStop = True
  accel_stop, _, _ = loc.update(True, cs, plan, [-3.5, 2.0], 0.01, radar)
  assert loc.long_control_state == lc_mod.LongCtrlState.stopping
  assert accel_stop == pytest.approx(-0.75 - 1.0 * DT_CTRL)

  # softHoldActive 시 즉시 stopAccel(-2.0) 인가
  cs.softHoldActive = 2
  accel_hold, _, _ = loc.update(True, cs, plan, [-3.5, 2.0], 0.01, radar)
  assert loc.long_control_state == lc_mod.LongCtrlState.stopping
  assert accel_hold == pytest.approx(-2.0)


def test_hyundai_jerk_stock_e2e_releases_bottleneck():
  from opendbc.car.hyundai.carcontroller import HyundaiJerk
  from opendbc.car.hyundai.values import HyundaiFlags

  jerk_stock = HyundaiJerk(stock_e2e_longitudinal=True)
  cp_can = SimpleNamespace(flags=0)
  cp_canfd = SimpleNamespace(flags=HyundaiFlags.CANFD.value)
  cs = SimpleNamespace(out=SimpleNamespace(aEgo=0.0, brakePressed=False, gasPressed=False, carrotCruise=1, vEgo=10.0), softHoldActive=0)
  actuators_pid = SimpleNamespace(longControlState=car.CarControl.Actuators.LongControlState.pid, jerk=0.0)
  actuators_stop = SimpleNamespace(longControlState=car.CarControl.Actuators.LongControlState.stopping, jerk=0.0)
  hud = SimpleNamespace(atcDistance=0)

  # Legacy CAN: 검증된 carrot jerk_u(하한 0.5) & ComfortBand 식 유지 + JerkLowerLimit=5.0 개방
  jerk_stock.make_jerk(cp_can, cs, -1.5, actuators_pid, hud)
  assert jerk_stock.jerk_u == pytest.approx(0.5)
  assert jerk_stock.jerk_l == pytest.approx(5.0)
  assert jerk_stock.cb_upper == pytest.approx(0.9 + (-1.5) * 0.2)
  assert jerk_stock.cb_lower == pytest.approx(0.8 + (-1.5) * 0.2)

  # Legacy CAN off 상태: cb=0, jerk_u/l=5.0
  actuators_off = SimpleNamespace(longControlState=car.CarControl.Actuators.LongControlState.off, jerk=0.0)
  jerk_stock.make_jerk(cp_can, cs, 0.0, actuators_off, hud)
  assert jerk_stock.jerk_u == pytest.approx(5.0)
  assert jerk_stock.jerk_l == pytest.approx(5.0)
  assert jerk_stock.cb_upper == 0.0 and jerk_stock.cb_lower == 0.0

  # CAN-FD: 순정 설정 유지 (ComfortBand=0, stopping jerk_u=1.0, jerk_l=5.0)
  jerk_stock.make_jerk(cp_canfd, cs, -1.0, actuators_stop, hud)
  assert jerk_stock.jerk_u == pytest.approx(1.0)
  assert jerk_stock.jerk_l == pytest.approx(5.0)
  assert jerk_stock.cb_upper == 0.0 and jerk_stock.cb_lower == 0.0

  # carrotCruise 감속 개입 비활성
  cc = SimpleNamespace(cruiseControl=SimpleNamespace(override=False))
  jerk_stock.check_carrot_cruise(cc, cs, hud, False, 0.5, 0.5)
  assert jerk_stock.carrot_cruise == 0


# ---------------------------------------------------------------------------
# 7. 상시 횡방향(AlwaysLateral) 보존 & VCruiseCarrot 3단계 갭/오토크루즈/소프트홀드 유지
# ---------------------------------------------------------------------------

def test_always_lateral_preserved_when_longitudinal_disengaged(monkeypatch):
  try:
    import tinygrad  # noqa: F401
  except ModuleNotFoundError:
    if "openpilot.selfdrive.modeld.modeld" not in sys.modules:
      modeld_stub = ModuleType("openpilot.selfdrive.modeld.modeld")
      modeld_stub.LAT_SMOOTH_SECONDS = 0.0
      monkeypatch.setitem(sys.modules, "openpilot.selfdrive.modeld.modeld", modeld_stub)
  from openpilot.selfdrive.controls.controlsd import lateral_control_allowed

  assert lateral_control_allowed(
    selfdrive_active=False,
    always_lateral=True,
    lat_enabled=True,
    steer_fault_temporary=False,
    steer_fault_permanent=False,
    below_min_speed=False,
    standstill=False,
    steer_at_standstill=False,
  ) is True


def test_vcruise_carrot_stock_e2e_keeps_autocruise_softhold_and_3level_gap(monkeypatch):
  import openpilot.selfdrive.car.cruise as cruise_mod

  fake_params = FakeParams({
    STOCK_E2E_LONGITUDINAL_PARAM: True,
    "LongitudinalPersonality": 0,
    "LongitudinalPersonalityMax": 4,
    "CruiseGapLevels": 4,
    "AutoCruiseControl": 1,
    "AutoGasTokSpeed": 30,
    "ApplyModelSpeed": -80,
    "AutoEngage": 1,
    "CruiseButtonMode": 2,
    "CruiseSpeedUnit": 10,
    "CruiseSpeedUnitBasic": 1,
    "CruiseButtonLongDelay": 40,
  })
  monkeypatch.setattr(cruise_mod, "Params", lambda *a, **kw: fake_params)

  cp = SimpleNamespace(brand="hyundai", pcmCruise=False, openpilotLongitudinalControl=True)
  vc = cruise_mod.VCruiseCarrot(cp)
  assert vc.stock_e2e_longitudinal is True
  assert vc._lat_enabled is True  # AutoEngage 횡방향 유지

  # ApplyModelSpeed가 설정돼 있어도 StockE2E ON에서는 v_cruise를 깎지 않음
  vc.applyModelSpeed = -0.8
  vc.model_v_kph = 40.0
  vc.nRoadLimitSpeed = 80.0
  vc.autoSpeedUptoRoadSpeedLimit = 0.0
  vc._pause_auto_speed_up = False
  assert vc._auto_speed_up(80.0) == pytest.approx(80.0)

  # 갭 버튼은 3단계(0, 1, 2) 순정 범위 내에서만 순환
  seen = set()
  for _ in range(6):
    cur = fake_params.get_int("LongitudinalPersonality")
    nxt = cruise_mod.next_gap_personality(cur, min(cruise_mod.cruise_gap_levels(4, STOCK_E2E_PERSONALITY_MAX), STOCK_E2E_PERSONALITY_MAX))
    fake_params.put_int("LongitudinalPersonality", nxt)
    seen.add(nxt)
  assert seen == {0, 1, 2}

  # 소프트홀드는 디스인게이지 정차 브레이크 0.6초 후 정상 발동
  vc.autoCruiseControl = 1
  vc.autoCruiseControl_cancel_timer = 0
  cs_stopped = SimpleNamespace(
    gasPressed=False, brakePressed=True, vEgo=0.0, vEgoCluster=0.0,
    gearShifter=cruise_mod.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  cc_off = SimpleNamespace(enabled=False)
  for _ in range(65):
    vc._prepare_brake_gas(cs_stopped, cc_off)
  assert vc._soft_hold_active == 1

  # AutoGasTokSpeed(엑셀톡) 활성화 확인
  vc._soft_hold_active = 0
  vc.autoGasTokSpeed = 30
  vc.autoCruiseControl_cancel_timer = 0
  vc.v_cruise_kph = 50.0
  vc.v_ego_kph_set = 43.0
  vc.disengage_on_accelerator = False
  vc.d_rel = 0.0
  cruise_calls = []
  monkeypatch.setattr(vc, "_cruise_control", lambda *args, **kwargs: cruise_calls.append(args))
  cs_gas = SimpleNamespace(
    gasPressed=True, gas=0.3, brakePressed=False, vEgo=12.0, vEgoCluster=12.0,
    leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.0,
    gearShifter=cruise_mod.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  vc._prepare_brake_gas(cs_gas, cc_off)
  cs_gas_rel = SimpleNamespace(
    gasPressed=False, gas=0.0, brakePressed=False, vEgo=12.0, vEgoCluster=12.0,
    leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.0,
    gearShifter=cruise_mod.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True),
  )
  vc._prepare_brake_gas(cs_gas_rel, cc_off)
  assert vc._gas_tok is True
  vc._update_cruise_state(cs_gas_rel, cc_off, 50.0)
  assert any(call[0] == 1 and "gas tok" in call[2] for call in cruise_calls)

  # StockE2E ON에서는 xState==3 엑셀 해제 시 크루즈를 강제 취소하지 않음
  cruise_calls.clear()
  vc._gas_tok = False
  vc.xState = 3
  vc._gas_pressed_count = -1
  vc.autoGasCancelSpeed = 0
  cc_on = SimpleNamespace(enabled=True)
  vc._update_cruise_state(cs_gas_rel, cc_on, 50.0)
  assert not any(call[0] == -1 and "traffic sign" in call[2] for call in cruise_calls)


# ---------------------------------------------------------------------------
# 8. HyundaiInterface 3단계/4단계 설정, OFF 회귀, SelfdriveD personality 클램프
# ---------------------------------------------------------------------------

def test_hyundai_interface_init_sets_3level_when_stock_e2e_and_4level_when_off(monkeypatch):
  import opendbc.car.hyundai.interface as hyundai_iface

  cp_on = SimpleNamespace(
    openpilotLongitudinalControl=True,
    flags=hyundai_iface.HyundaiFlags.CANFD_CAMERA_SCC.value,
    extFlags=0,
    carFingerprint="HYUNDAI_TEST",
  )

  params_on = FakeParams({
    STOCK_E2E_LONGITUDINAL_PARAM: True,
    "LongitudinalPersonality": 3,
    "EnableRadarTracks": 0,
  })
  monkeypatch.setattr(hyundai_iface, "Params", lambda: params_on)
  hyundai_iface.CarInterface.init(cp_on, lambda *a: [], lambda *a: None)
  assert params_on.get_int("LongitudinalPersonalityMax") == 3
  assert params_on.get_int("LongitudinalPersonality") == 2

  params_off = FakeParams({
    STOCK_E2E_LONGITUDINAL_PARAM: False,
    "LongitudinalPersonality": 3,
    "EnableRadarTracks": 0,
  })
  monkeypatch.setattr(hyundai_iface, "Params", lambda: params_off)
  hyundai_iface.CarInterface.init(cp_on, lambda *a: [], lambda *a: None)
  assert params_off.get_int("LongitudinalPersonalityMax") == 4
  assert params_off.get_int("LongitudinalPersonality") == 3


def test_longitudinal_planner_off_mode_preserves_legacy_carrot(monkeypatch):
  _install_fake_acados(monkeypatch)
  import openpilot.selfdrive.controls.lib.longitudinal_planner as lp_mod

  fake_params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: False})
  monkeypatch.setattr(lp_mod, "Params", lambda: fake_params)
  cp = SimpleNamespace(
    brand="hyundai",
    flags=0,
    openpilotLongitudinalControl=True,
    longitudinalActuatorDelay=0.5,
  )
  planner = lp_mod.LongitudinalPlanner(cp, init_v=10.0, init_a=0.0, dt=DT_MDL)
  assert planner.stock_e2e_longitudinal is False
  called = {"stock": False}
  monkeypatch.setattr(planner, "_update_stock_e2e", lambda *a, **kw: called.__setitem__("stock", True))
  assert called["stock"] is False


def test_modeld_get_action_from_model_stock_e2e_should_stop():
  modeld_path = Path(__file__).parents[2] / "modeld" / "modeld.py"
  helpers_path = Path(__file__).parents[1] / "lib" / "drive_helpers.py"
  namespace = {
    "np": np,
    "ModelConstants": ModelConstants,
    "Plan": Plan,
    "log": SimpleNamespace(ModelDataV2=SimpleNamespace(Action=SimpleNamespace)),
    "DT_MDL": DT_MDL,
  }
  names = {
    "get_action_from_model",
    "get_accel_from_plan",
    "get_accel_from_plan_stock",
    "get_curvature_from_plan",
    "get_curvature_from_plan_stock",
    "should_stop",
    "curv_from_psis",
    "smooth_value",
    "MIN_SPEED",
    "MIN_STABLE_DELAY",
    "LONG_SMOOTH_SECONDS",
    "MIN_LAT_CONTROL_SPEED",
  }
  for src in (helpers_path, modeld_path):
    tree = ast.parse(src.read_text(encoding="utf-8"))
    body = [
      node for node in tree.body
      if (isinstance(node, ast.FunctionDef) and node.name in names)
      or (isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id in names for t in node.targets))
    ]
    exec(compile(ast.Module(body=body, type_ignores=[]), str(src), "exec"), namespace)

  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  plan[0, :, Plan.VELOCITY][:, 0] = 0.25  # Carrot vEgoStopping=0.05 기준으로는 주행 판정
  plan[0, :, Plan.ACCELERATION][:, 0] = 0.0
  output = {"plan": plan, "action": np.array([[0.0, 0.05]])}
  prev = SimpleNamespace(desiredCurvature=0.0, desiredAcceleration=0.5, desiredVelocity=0.25)

  # StockE2E ON: action 기반 should_stop(v=0.25 < 0.3, a=0.05 < 0.1) -> True
  act_on = namespace["get_action_from_model"](output, prev, 0.3, 0.8, 0.25, 0.0, 0.05, stock_e2e_longitudinal=True)
  assert act_on.shouldStop is True

  # StockE2E OFF: Carrot plan 기반 vEgoStopping=0.05 -> False
  act_off = namespace["get_action_from_model"](output, prev, 0.3, 0.8, 0.25, 0.0, 0.05, stock_e2e_longitudinal=False)
  assert act_off.shouldStop is False

  # StockE2E ON에서 action 가속 >= 0.1이면 정지 해제(출발 허용)
  output_go = {"plan": plan, "action": np.array([[0.0, 0.35]])}
  act_go = namespace["get_action_from_model"](output_go, prev, 0.3, 0.8, 0.25, 0.0, 0.05, stock_e2e_longitudinal=True)
  assert act_go.shouldStop is False


def test_selfdrived_read_personality_param_clamps_only_in_stock_e2e():
  from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

  fake_on = SimpleNamespace(
    params=FakeParams({"LongitudinalPersonality": "3"}),
    stock_e2e_longitudinal=True,
  )
  fake_off = SimpleNamespace(
    params=FakeParams({"LongitudinalPersonality": "3"}),
    stock_e2e_longitudinal=False,
  )
  assert SelfdriveD.read_personality_param(fake_on) == 2
  assert SelfdriveD.read_personality_param(fake_off) == 3


# ---------------------------------------------------------------------------
# 9. 교차 검수 지적사항 회귀 테스트 (상시조향 재시작 차단, 정차 0.3초 브레이크, Mici 저장 순서, 엘란트라 CP, 3단 갭)
# ---------------------------------------------------------------------------

def test_onroad_toggle_safety_guard_blocks_always_lateral_and_softhold():
  cp_elantra = SimpleNamespace(openpilotLongitudinalControl=True, alphaLongitudinalAvailable=True)
  cp_stock_acc = SimpleNamespace(openpilotLongitudinalControl=False, alphaLongitudinalAvailable=True)

  def make_ui(*, started=True, engaged=False, lat_active=False, long_active=False,
              standstill=True, v_ego=0.0, soft_hold=0, valid=True, cp=cp_elantra, has_long=False):
    sm = {
      "selfdriveState": SimpleNamespace(enabled=engaged),
      "carControl": SimpleNamespace(latActive=lat_active, longActive=long_active),
      "carState": SimpleNamespace(standstill=standstill, vEgo=v_ego, softHoldActive=soft_hold),
    }
    class _SM(dict):
      pass
    s = _SM(sm)
    s.alive = {k: valid for k in sm}
    s.valid = {k: valid for k in sm}
    return SimpleNamespace(
      CP=cp,
      has_longitudinal_control=has_long,
      started=started,
      engaged=started and engaged,
      sm=s,
    )

  # 엘란트라(EnableRadarTracks>0 -> opLong=True, AlphaLongitudinalEnabled=False)에서 오프로드 전환 허용
  assert has_stock_e2e_longitudinal_support(cp_elantra, False) is True
  assert can_toggle_stock_e2e_longitudinal(make_ui(started=False, cp=cp_elantra, has_long=False)) is True
  # 순정 ACC 전용 차량은 has_longitudinal_control=True여도 실제 CP=False를 우선해 차단
  assert has_stock_e2e_longitudinal_support(cp_stock_acc, False) is False
  assert has_stock_e2e_longitudinal_support(cp_stock_acc, True) is False
  assert can_toggle_stock_e2e_longitudinal(make_ui(started=False, cp=cp_stock_acc, has_long=True)) is False

  # P0 재현: 롱컨 OFF + 상시 조향 ON + 54 km/h(15 m/s) 주행 중 차단
  assert can_toggle_stock_e2e_longitudinal(make_ui(lat_active=True, standstill=False, v_ego=15.0)) is False
  # 주행 중(조향 OFF라도 정차 아님) 차단
  assert can_toggle_stock_e2e_longitudinal(make_ui(lat_active=False, standstill=False, v_ego=5.0)) is False
  # 정차 중이라도 소프트홀드 작동 중이면 차단
  assert can_toggle_stock_e2e_longitudinal(make_ui(standstill=True, v_ego=0.0, soft_hold=2)) is False
  # 정차 중이라도 조향 활성 상태면 차단
  assert can_toggle_stock_e2e_longitudinal(make_ui(lat_active=True, standstill=True, v_ego=0.0)) is False
  # 텔레메트리 비정상이면 fail-closed 차단
  assert can_toggle_stock_e2e_longitudinal(make_ui(valid=False)) is False
  # 정차 + 조향/롱컨 OFF + 소프트홀드 OFF + 정상 수신 시에만 온로드 허용
  assert can_toggle_stock_e2e_longitudinal(make_ui()) is True


def test_stopped_brief_brake_release_does_not_auto_engage_cruise_in_stock_e2e(monkeypatch):
  import openpilot.selfdrive.car.cruise as cruise_mod

  for stock_on in (True, False):
    fake_params = FakeParams({
      STOCK_E2E_LONGITUDINAL_PARAM: stock_on,
      "AutoCruiseControl": 1,
      "AutoGasTokSpeed": 30,
      "AutoEngage": 1,
      "CruiseButtonMode": 2,
      "CruiseSpeedUnit": 10,
      "CruiseSpeedUnitBasic": 1,
      "CruiseButtonLongDelay": 40,
    })
    monkeypatch.setattr(cruise_mod, "Params", lambda *a, **kw: fake_params)
    cp = SimpleNamespace(brand="hyundai", pcmCruise=False, openpilotLongitudinalControl=True)
    vc = cruise_mod.VCruiseCarrot(cp)
    vc.autoCruiseControl = 1
    vc.autoCruiseControl_cancel_timer = 0
    vc.autoGasTokSpeed = 30
    vc.disengage_on_accelerator = False
    vc.applyModelSpeed = 0.0
    vc.autoSpeedUptoRoadSpeedLimit = 0.0
    vc.nRoadLimitSpeed = 60.0
    vc._pause_auto_speed_up = False
    vc.d_rel = 0.0
    vc.xState = 5  # e2eStopped (정차 중 planner shouldStop=True로 전달된 상태)
    vc.v_ego_kph_set = 0.0
    calls = []
    monkeypatch.setattr(vc, "_cruise_control", lambda *a, **kw: calls.append(a))

    cc_off = SimpleNamespace(enabled=False)
    cs_brake = SimpleNamespace(
      gasPressed=False, gas=0.0, brakePressed=True, vEgo=0.0, vEgoCluster=0.0,
      leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.0,
      gearShifter=cruise_mod.GearShifter.drive,
      cruiseState=SimpleNamespace(available=True),
    )
    cs_release = SimpleNamespace(
      gasPressed=False, gas=0.0, brakePressed=False, vEgo=0.0, vEgoCluster=0.0,
      leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.0,
      gearShifter=cruise_mod.GearShifter.drive,
      cruiseState=SimpleNamespace(available=True),
    )
    # 0.3초(30프레임 < 60프레임 소프트홀드 성립 전) 브레이크 밟았다 해제
    for _ in range(30):
      vc._prepare_brake_gas(cs_brake, cc_off)
    assert vc._soft_hold_active == 0
    vc._prepare_brake_gas(cs_release, cc_off)
    assert vc._brake_pressed_count == -1
    vc._update_cruise_state(cs_release, cc_off, 30.0)

    if stock_on:
      assert not any(c[0] == 1 for c in calls), f"StockE2E ON에서 선행차/소프트홀드 없이 자동 인게이지 발생: {calls}"
    else:
      assert any(c[0] == 1 and "traffic sign" in c[2] for c in calls)


def test_cruise_gap_button_cycles_3_levels_even_if_cruise_gap_levels_is_2(monkeypatch):
  import openpilot.selfdrive.car.cruise as cruise_mod

  fake_params = FakeParams({
    STOCK_E2E_LONGITUDINAL_PARAM: True,
    "LongitudinalPersonality": 0,
    "LongitudinalPersonalityMax": 3,
    "CruiseGapLevels": 2,
    "AutoEngage": 1,
    "CruiseButtonMode": 2,
    "CruiseSpeedUnit": 10,
    "CruiseSpeedUnitBasic": 1,
    "CruiseButtonLongDelay": 40,
  })
  monkeypatch.setattr(cruise_mod, "Params", lambda *a, **kw: fake_params)
  cp = SimpleNamespace(brand="hyundai", pcmCruise=False, openpilotLongitudinalControl=True)
  vc = cruise_mod.VCruiseCarrot(cp)
  vc._paddle_mode = 0
  vc.v_cruise_kph = 60.0
  vc.v_cruise_cluster_kph = 60.0
  vc.autoGasTokSpeed = 30
  vc.disengage_on_accelerator = False
  vc.v_ego_kph_set = 36.0
  vc.d_rel = 0.0
  vc.applyModelSpeed = 0.0
  vc.autoSpeedUptoRoadSpeedLimit = 0.0
  vc.autoCruiseControl = 0
  vc.autoCruiseControl_cancel_timer = 0
  vc.autoGasCancelSpeed = 0
  vc.aTarget = 0.0
  vc.xState = 4
  vc.cruiseOnDist = 0.0
  vc.button_cnt = 0
  monkeypatch.setattr(vc, "_prepare_buttons", lambda _cs, vk, _rem: (vk, cruise_mod.ButtonType.gapAdjustCruise, False))
  monkeypatch.setattr(vc, "_carrot_command", lambda vk, bt, lp: (vk, bt, lp))
  monkeypatch.setattr(vc, "_update_cruise_state", lambda _cs, _cc, vk: vk)

  cs = SimpleNamespace(
    canValid=True,
    vEgo=10.0, vEgoCluster=10.0, gasPressed=False, gas=0.0, brakePressed=False,
    leftBlinker=False, rightBlinker=False, steeringAngleDeg=0.0,
    pcmCruiseGap=0, buttonEvents=[],
    gearShifter=cruise_mod.GearShifter.drive,
    cruiseState=SimpleNamespace(available=True, speed=0.0, speedCluster=0.0, standstill=False),
  )
  cc = SimpleNamespace(enabled=True, longActive=True)
  seen = []
  for _ in range(4):
    vc._update_cruise_buttons(cs, cc, 60.0)
    seen.append(fake_params.get_int("LongitudinalPersonality"))
  assert seen == [2, 1, 0, 2]


def test_toggles_layout_blocks_mid_drive_always_lateral_and_syncs_3_vs_4_buttons():
  """ui/layouts/settings/toggles.py 실제 _toggle_callback/_sync_personality_ui 검증."""
  toggles_path = Path(__file__).parents[2] / "ui" / "layouts" / "settings" / "toggles.py"
  tree = ast.parse(toggles_path.read_text(encoding="utf-8"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "TogglesLayout")
  methods = {
    n.name: n for n in cls.body
    if isinstance(n, ast.FunctionDef) and n.name in ("_sync_personality_ui", "_toggle_callback")
  }

  params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True, "LongitudinalPersonality": 3})
  sm_data = {
    "selfdriveState": SimpleNamespace(enabled=False),
    "carControl": SimpleNamespace(latActive=True, longActive=False),
    "carState": SimpleNamespace(standstill=False, vEgo=15.0, softHoldActive=0),
  }
  class _SM(dict):
    pass
  sm = _SM(sm_data)
  sm.alive = {k: True for k in sm_data}
  sm.valid = {k: True for k in sm_data}
  fake_ui = SimpleNamespace(
    CP=SimpleNamespace(openpilotLongitudinalControl=True, alphaLongitudinalAvailable=True),
    has_longitudinal_control=False,
    started=True,
    engaged=False,
    sm=sm,
  )

  ns = {
    "ui_state": fake_ui,
    "RIGHT_ITEM_PADDING": 20,
    "STOCK_E2E_LONGITUDINAL_PARAM": STOCK_E2E_LONGITUDINAL_PARAM,
    "STOCK_E2E_PERSONALITY_MAX": STOCK_E2E_PERSONALITY_MAX,
    "can_toggle_stock_e2e_longitudinal": can_toggle_stock_e2e_longitudinal,
    "normalize_stock_e2e_personality_int": normalize_stock_e2e_personality_int,
  }
  exec(compile(ast.Module(body=list(methods.values()), type_ignores=[]), str(toggles_path), "exec"), ns)

  class FakeAction:
    def __init__(self, state=True):
      self.state = state
      self.buttons = ["a", "b", "c", "d"]
      self.button_width = 255
      self.width = 0
      self.selected = 0
    def set_state(self, s):
      self.state = bool(s)
    def set_selected_button(self, idx):
      self.selected = idx

  toggle_action = FakeAction(True)
  pers_action = FakeAction()
  updated = []
  layout = SimpleNamespace(
    _params=params,
    _toggles={STOCK_E2E_LONGITUDINAL_PARAM: SimpleNamespace(action_item=toggle_action)},
    _toggle_defs={STOCK_E2E_LONGITUDINAL_PARAM: ("t", "d", "i", True)},
    _long_personality_setting=SimpleNamespace(action_item=pers_action),
    _personality_buttons_4=["A", "S", "R", "MR"],
    _personality_buttons_3=["A", "S", "R"],
    _update_toggles=lambda: updated.append(True),
  )

  # 1) 상시조향 54 km/h 주행 중 토글 OFF 시도 -> 거부, 저장/재시작 요청 없음
  ns["_toggle_callback"](layout, False, STOCK_E2E_LONGITUDINAL_PARAM)
  assert params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM) is True
  assert params.get_bool("OnroadCycleRequested") is False
  assert toggle_action.state is True

  # 2) ON일 때 3버튼, OFF일 때 4버튼 동기화
  ns["_sync_personality_ui"](layout, True)
  assert len(pers_action.buttons) == 3
  assert pers_action.selected == 2
  ns["_sync_personality_ui"](layout, False)
  assert len(pers_action.buttons) == 4
  assert pers_action.selected == 3

  # 3) 정차 + 조향/롱컨 OFF + 소프트홀드 OFF 전환 허용
  sm["carControl"].latActive = False
  sm["carState"].standstill = True
  sm["carState"].vEgo = 0.0
  ns["_toggle_callback"](layout, False, STOCK_E2E_LONGITUDINAL_PARAM)
  assert params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM) is False
  assert params.get_bool("OnroadCycleRequested") is True


def test_mici_toggle_save_order_and_safety_lock_from_production_source():
  """mici/layouts/settings/toggles.py의 실제 _on_stock_e2e_toggle이 BigParamControl 순서에서도 ON<->OFF 저장 및 잠금을 준수하는지 검증."""
  toggles_path = Path(__file__).parents[2] / "ui" / "mici" / "layouts" / "settings" / "toggles.py"
  tree = ast.parse(toggles_path.read_text(encoding="utf-8"))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "TogglesLayoutMici")
  methods = {
    n.name: n for n in cls.body
    if isinstance(n, ast.FunctionDef) and n.name in ("_sync_personality_ui", "_update_toggles", "_on_stock_e2e_toggle")
  }

  params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True, "LongitudinalPersonality": 3})
  restarts = []
  sm_ok = {"selfdriveState": SimpleNamespace(enabled=False), "carControl": SimpleNamespace(latActive=False, longActive=False), "carState": SimpleNamespace(standstill=True, vEgo=0.0, softHoldActive=0)}
  class _SM(dict):
    pass
  sm = _SM(sm_ok)
  sm.alive = {k: True for k in sm_ok}
  sm.valid = {k: True for k in sm_ok}
  fake_ui = SimpleNamespace(
    params=params,
    CP=SimpleNamespace(openpilotLongitudinalControl=True, alphaLongitudinalAvailable=True),
    has_longitudinal_control=False,
    started=True,
    engaged=False,
    sm=sm,
    update_params=lambda: None,
  )

  ns = {
    "ui_state": fake_ui,
    "STOCK_E2E_LONGITUDINAL_PARAM": STOCK_E2E_LONGITUDINAL_PARAM,
    "STOCK_E2E_PERSONALITY_MAX": STOCK_E2E_PERSONALITY_MAX,
    "can_toggle_stock_e2e_longitudinal": can_toggle_stock_e2e_longitudinal,
    "has_stock_e2e_longitudinal_support": has_stock_e2e_longitudinal_support,
    "normalize_stock_e2e_personality_int": normalize_stock_e2e_personality_int,
    "restart_needed_callback": lambda state: restarts.append(state),
  }
  exec(compile(ast.Module(body=list(methods.values()), type_ignores=[]), str(toggles_path), "exec"), ns)

  class FakeBigParamControl:
    def __init__(self, key, checked, cb):
      self.param = key
      self._checked = checked
      self._cb = cb
      self.visible = True
    def set_checked(self, v):
      self._checked = bool(v)
    def set_visible(self, v):
      self.visible = bool(v)
    def click(self):
      # BigToggle -> BigParamControl 실제 실행 순서 재현
      self._checked = not self._checked
      self._cb(self._checked)
      params.put_bool(self.param, self._checked)

  class FakeMultiToggle:
    def __init__(self, opts):
      self._options = list(opts)
      self.value = opts[0]
      self.visible = True
    def set_value(self, v):
      self.value = v
    def set_visible(self, v):
      self.visible = bool(v)

  layout = SimpleNamespace(
    _personality_options_4=["aggressive", "standard", "relaxed", "moreRelaxed"],
    _personality_options_3=["aggressive", "standard", "relaxed"],
  )
  layout._sync_personality_ui = lambda on: ns["_sync_personality_ui"](layout, on)
  layout._update_toggles = lambda: ns["_update_toggles"](layout)
  layout._on_stock_e2e_toggle = lambda st: ns["_on_stock_e2e_toggle"](layout, st)
  layout._stock_e2e_btn = FakeBigParamControl(STOCK_E2E_LONGITUDINAL_PARAM, True, layout._on_stock_e2e_toggle)
  layout._experimental_btn = FakeBigParamControl("ExperimentalMode", False, lambda _s: None)
  layout._personality_toggle = FakeMultiToggle(layout._personality_options_4)
  layout._refresh_toggles = (
    (STOCK_E2E_LONGITUDINAL_PARAM, layout._stock_e2e_btn),
    ("ExperimentalMode", layout._experimental_btn),
  )

  # 1) 정차 안전 상태에서 ON -> OFF: 저장 성공 & 4단계 복귀 & 재시작 요청
  layout._stock_e2e_btn.click()
  assert params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM) is False
  assert layout._stock_e2e_btn._checked is False
  assert len(layout._personality_toggle._options) == 4
  assert restarts == [False]

  # 2) 상시 조향 주행 중 OFF -> ON 시도: 차단, 저장/재시작 없음
  sm["carControl"].latActive = True
  sm["carState"].standstill = False
  sm["carState"].vEgo = 15.0
  layout._stock_e2e_btn.click()
  assert params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM) is False
  assert layout._stock_e2e_btn._checked is False
  assert restarts == [False]

  # 3) 정차 복귀 후 OFF -> ON: 저장 성공, personality 3->2 클램프, 3옵션 전환 & 재시작 요청
  sm["carControl"].latActive = False
  sm["carState"].standstill = True
  sm["carState"].vEgo = 0.0
  layout._stock_e2e_btn.click()
  assert params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM) is True
  assert layout._stock_e2e_btn._checked is True
  assert params.get("LongitudinalPersonality") == 2
  assert len(layout._personality_toggle._options) == 3
  assert layout._personality_toggle.value == "relaxed"
  assert restarts == [False, True]


def test_stock_e2e_badge_assets_exist_and_valid():
  repo_root = Path(__file__).resolve().parents[4]
  assets = (
    repo_root / "openpilot" / "selfdrive" / "assets" / "icons" / "stock_e2e.png",
    repo_root / "openpilot" / "selfdrive" / "assets" / "icons" / "stock_e2e_grey.png",
    repo_root / "openpilot" / "selfdrive" / "assets" / "icons_mici" / "stock_e2e.png",
  )
  for asset in assets:
    assert asset.is_file(), f"missing asset: {asset}"
    data = asset.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    assert len(data) > 1000


def test_stock_e2e_keeps_road_cam_fov_and_preserves_experimental_wide_cam():
  import ast

  repo_root = Path(__file__).resolve().parents[4]
  views = (
    (repo_root / "openpilot" / "selfdrive" / "ui" / "onroad" / "augmented_road_view.py", 10.0, 15.0),
    (repo_root / "openpilot" / "selfdrive" / "ui" / "mici" / "onroad" / "augmented_road_view.py", 5.0, 10.0),
  )
  for path, wide_max, road_min in views:
    src = path.read_text(encoding="utf-8")
    tree = ast.parse(src)
    cls_node = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == "AugmentedRoadView")
    fn_node = next(n for n in cls_node.body if isinstance(n, ast.FunctionDef) and n.name == "_switch_stream_if_needed")

    ui_state_stub = SimpleNamespace(stock_e2e_longitudinal=True)
    ns = {
      "ui_state": ui_state_stub,
      "ROAD_CAM": "ROAD_CAM",
      "WIDE_CAM": "WIDE_CAM",
      "WIDE_CAM_MAX_SPEED": wide_max,
      "ROAD_CAM_MIN_SPEED": road_min,
    }
    exec(compile(ast.Module(body=[fn_node], type_ignores=[]), str(path), "exec"), ns)
    switch_fn = ns["_switch_stream_if_needed"]

    switched = []
    view = SimpleNamespace(
      available_streams=["ROAD_CAM", "WIDE_CAM"],
      stream_type="ROAD_CAM",
    )
    def _switch(target):
      view.stream_type = target
      switched.append(target)
    view.switch_stream = _switch

    sm_low_exp = {
      "selfdriveState": SimpleNamespace(experimentalMode=True),
      "carState": SimpleNamespace(vEgo=2.0),
    }

    # Stock 1.0 E2E ON: experimentalMode=True + 저속이어도 일반 화각(ROAD_CAM) 유지
    switch_fn(view, sm_low_exp)
    assert view.stream_type == "ROAD_CAM"
    assert switched == []

    # Stock 1.0 E2E OFF + 실험모드 ON: 기존처럼 저속에서 광각(WIDE_CAM) 전환 유지
    ui_state_stub.stock_e2e_longitudinal = False
    switch_fn(view, sm_low_exp)
    assert view.stream_type == "WIDE_CAM"
    assert switched == ["WIDE_CAM"]

    # 광각 상태에서 Stock 1.0 E2E ON이면 즉시 ROAD_CAM 복귀
    ui_state_stub.stock_e2e_longitudinal = True
    switch_fn(view, sm_low_exp)
    assert view.stream_type == "ROAD_CAM"
    assert switched == ["WIDE_CAM", "ROAD_CAM"]


def test_stock_e2e_ui_widgets_use_dedicated_badge():
  import ast

  repo_root = Path(__file__).resolve().parents[4]

  # 1) Onroad ExpButton: Stock E2E ON -> 전용 배지 텍스처, OFF -> 기존 실험/핸들 아이콘
  exp_btn_path = repo_root / "openpilot" / "selfdrive" / "ui" / "onroad" / "exp_button.py"
  exp_tree = ast.parse(exp_btn_path.read_text(encoding="utf-8"))
  exp_cls = next(n for n in exp_tree.body if isinstance(n, ast.ClassDef) and n.name == "ExpButton")
  exp_render = next(n for n in exp_cls.body if isinstance(n, ast.FunctionDef) and n.name == "_render")

  drawn_textures = []
  rl_stub = SimpleNamespace(
    Rectangle=lambda x, y, w, h: SimpleNamespace(x=x, y=y, width=w, height=h),
    Vector2=lambda x, y: (x, y),
    draw_circle=lambda *a, **kw: None,
    draw_texture_ex=lambda tex, *a, **kw: drawn_textures.append(tex.name),
  )
  ui_state_stub = SimpleNamespace(stock_e2e_longitudinal=True)
  exp_ns = {"rl": rl_stub, "ui_state": ui_state_stub}
  exec(compile(ast.Module(body=[exp_render], type_ignores=[]), str(exp_btn_path), "exec"), exp_ns)

  btn = SimpleNamespace(
    _rect=SimpleNamespace(x=0, y=0, width=100, height=100),
    _white_color=SimpleNamespace(a=255),
    _black_bg=None,
    is_pressed=False,
    _engageable=True,
    _txt_wheel=SimpleNamespace(name="wheel", width=80, height=80),
    _txt_exp=SimpleNamespace(name="exp", width=80, height=80),
    _txt_stock_e2e=SimpleNamespace(name="stock_e2e", width=80, height=80),
    _held_or_actual_mode=lambda: True,
  )
  exp_ns["_render"](btn, btn._rect)
  ui_state_stub.stock_e2e_longitudinal = False
  exp_ns["_render"](btn, btn._rect)
  btn._held_or_actual_mode = lambda: False
  exp_ns["_render"](btn, btn._rect)
  assert drawn_textures == ["stock_e2e", "exp", "wheel"]

  # 2) MiciHomeLayout: Stock E2E ON -> 전용 배지만 표시, 실험모드 원자 아이콘 숨김
  mici_home_path = repo_root / "openpilot" / "selfdrive" / "ui" / "mici" / "layouts" / "home.py"
  mici_tree = ast.parse(mici_home_path.read_text(encoding="utf-8"))
  mici_cls = next(n for n in mici_tree.body if isinstance(n, ast.ClassDef) and n.name == "MiciHomeLayout")
  mici_upd = next(n for n in mici_cls.body if isinstance(n, ast.FunctionDef) and n.name == "_update_params")
  mici_params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True, "ExperimentalMode": True})
  mici_ui_state = SimpleNamespace(
    params=mici_params,
    CP=SimpleNamespace(openpilotLongitudinalControl=True),
    has_longitudinal_control=True,
  )
  mici_ns = {
    "ui_state": mici_ui_state,
    "STOCK_E2E_LONGITUDINAL_PARAM": STOCK_E2E_LONGITUDINAL_PARAM,
    "has_stock_e2e_longitudinal_support": has_stock_e2e_longitudinal_support,
  }
  exec(compile(ast.Module(body=[mici_upd], type_ignores=[]), str(mici_home_path), "exec"), mici_ns)
  mici_home = SimpleNamespace(_stock_e2e_mode=False, _experimental_mode=False)
  mici_ns["_update_params"](mici_home)
  assert mici_home._stock_e2e_mode is True
  assert mici_home._experimental_mode is False

  mici_params.put_bool(STOCK_E2E_LONGITUDINAL_PARAM, False)
  mici_ns["_update_params"](mici_home)
  assert mici_home._stock_e2e_mode is False
  assert mici_home._experimental_mode is True

  # 3) TogglesLayout & exp_mode_button.py 전용 배지 에셋 참조 확인
  toggles_src = (repo_root / "openpilot" / "selfdrive" / "ui" / "layouts" / "settings" / "toggles.py").read_text(encoding="utf-8")
  assert '"stock_e2e.png"' in toggles_src
  exp_mode_src = (repo_root / "openpilot" / "selfdrive" / "ui" / "widgets" / "exp_mode_button.py").read_text(encoding="utf-8")
  assert '"icons/stock_e2e_grey.png"' in exp_mode_src
  assert "self.stock_e2e_pixmap" in exp_mode_src


def test_stock_e2e_lead_preview_hybrid_bounds_identity_and_safety(monkeypatch):
  """하이브리드 Phase 1: Stock 1.0 E2E 리드 전용 MPC lead_preview의 경계·비누적·트랙 교체·안전 리셋 검증."""
  _install_fake_acados(monkeypatch)
  import openpilot.selfdrive.controls.lib.longitudinal_planner as lp_mod
  from openpilot.selfdrive.carrot.carrot_functions import TrafficState, XState

  fake_params = FakeParams({STOCK_E2E_LONGITUDINAL_PARAM: True})
  monkeypatch.setattr(lp_mod, "Params", lambda: fake_params)

  cp = SimpleNamespace(
    brand="hyundai",
    flags=0,
    openpilotLongitudinalControl=True,
    longitudinalActuatorDelay=0.5,
  )
  planner = lp_mod.LongitudinalPlanner(cp, init_v=25.0, init_a=0.0, dt=DT_MDL)

  # 미래 구간에서 감속이 점점 강해지는 MPC 궤적 모사(a0=-0.4 -> t=2s에서 -2.0)
  t_mpc = lp_mod.T_IDXS_MPC
  def make_decel_traj(a0=-0.4, jerk=-0.8):
    a_sol = np.clip(a0 + jerk * t_mpc, -3.5, 2.0)
    v_sol = np.maximum(0.0, 25.0 + np.cumsum(np.concatenate(([0.0], 0.5 * (a_sol[:-1] + a_sol[1:]) * np.diff(t_mpc)))))
    j_sol = np.full(len(t_mpc) - 1, jerk)
    return v_sol, a_sol, j_sol

  orig_update_stock = planner.mpc.update_stock_e2e
  traj_state = {
    "a0": -0.4,
    "jerk": -0.8,
    "source": "lead0",
    "j0_override": None,
    "use_x0_a": False,
    "solution_status": 0,
  }

  def stub_update_stock(modelV2, radarstate, personality=log.LongitudinalPersonality.standard):
    orig_update_stock(modelV2, radarstate, personality=personality)
    a0 = float(planner.mpc.x0[2]) if traj_state["use_x0_a"] else traj_state["a0"]
    v_sol, a_sol, j_sol = make_decel_traj(a0, traj_state["jerk"])
    planner.mpc.v_solution = v_sol
    planner.mpc.a_solution = a_sol
    if traj_state["j0_override"] is not None:
      j_sol = j_sol.copy()
      j_sol[0] = traj_state["j0_override"]
    planner.mpc.j_solution = j_sol
    planner.mpc.solution_status = traj_state["solution_status"]
    if traj_state["source"] is not None:
      planner.mpc.source = traj_state["source"]

  monkeypatch.setattr(planner.mpc, "update_stock_e2e", stub_update_stock)

  now = time.monotonic()

  class FakeSM(dict):
    def __init__(self, data, radar_valid=True, radar_alive=True):
      super().__init__(data)
      self.seen = {k: True for k in data}
      self.alive = {k: True for k in data}
      self.valid = {k: True for k in data}
      self.valid["radarState"] = radar_valid
      self.alive["radarState"] = radar_alive
      self.recv_time = {k: now for k in data}

  def make_lead(status=True, radar=True, tid=10, d_rel=35.0, v_lead=22.0, a_lead=-2.0):
    return SimpleNamespace(
      status=status, radar=radar, radarTrackId=tid,
      dRel=d_rel, vLead=v_lead, aLeadK=a_lead, aLeadTau=1.5, modelProb=0.95,
    )

  def make_sm(*, lead1=None, lead2=None, v_ego=25.0, a_ego=0.0, e2e_a=0.5,
              gas=False, brake=False, standstill=False, force_decel=False,
              radar_valid=True, radar_alive=True, long_off=False):
    l1 = lead1 if lead1 is not None else make_lead()
    l2 = lead2 if lead2 is not None else make_lead(status=False, radar=False, tid=-1, a_lead=0.0)
    return FakeSM({
      "carState": SimpleNamespace(
        vEgo=v_ego, aEgo=a_ego, vCruise=100.0, vCluRatio=1.0,
        standstill=standstill, softHoldActive=0, gasPressed=gas, brakePressed=brake,
      ),
      "selfdriveState": SimpleNamespace(
        enabled=not long_off, personality=log.LongitudinalPersonality.standard, experimentalMode=True,
      ),
      "controlsState": SimpleNamespace(
        longControlState=lp_mod.LongCtrlState.off if long_off else lp_mod.LongCtrlState.pid,
        forceDecel=force_decel,
      ),
      "liveParameters": SimpleNamespace(roll=0.0),
      "radarState": SimpleNamespace(leadOne=l1, leadTwo=l2),
      "modelV2": SimpleNamespace(
        position=SimpleNamespace(x=[0.0, 200.0], t=[0.0, 10.0]),
        velocity=SimpleNamespace(x=[v_ego, v_ego]),
        orientationRate=SimpleNamespace(z=[0.0, 0.0]),
        leadsV3=[SimpleNamespace(a=[0.0] * len(ModelConstants.LEAD_T_IDXS)) for _ in range(2)],
        action=SimpleNamespace(desiredAcceleration=e2e_a, shouldStop=False, desiredVelocity=v_ego),
      ),
      "carrotMan": SimpleNamespace(desiredSpeed=250.0, activeCarrot=0, xDistToTurn=0.0, atcType=""),
    }, radar_valid=radar_valid, radar_alive=radar_alive)

  carrot = SimpleNamespace(events=[], soft_hold_active=0, atc_active=False, xState=XState.cruise, trafficState=TrafficState.off)

  # 1) 비전 전용 리드(radar=False)는 프리뷰를 시작하지 않음
  planner.update(make_sm(lead1=make_lead(radar=False, tid=-1, a_lead=-2.5)), carrot)
  assert planner.lead_preview == pytest.approx(0.0)
  assert planner.output_a_target == pytest.approx(planner.output_a_target_base)

  # 2) 유효 레이더 리드 급감속(aLead=-2.0): 프리뷰가 활성화되어 base보다 조기 감속하되 20프레임 동안 비누적(<= 0.08) 유지
  #    set_cur_state로 전달되는 mpc.x0[2]에 프리뷰 감속(-0.08)이 되먹임되지 않는지도 함께 검증한다.
  traj_state["j0_override"] = 0.4  # 양(+) MPC jerk가 있더라도 프리뷰 감속 중에는 <= 0으로 억제돼야 함
  prev_base = None
  for _ in range(20):
    planner.update(make_sm(lead1=make_lead(tid=10, a_lead=-2.0)), carrot)
    if prev_base is not None:
      assert planner.mpc.x0[2] == pytest.approx(prev_base)
    prev_base = planner.output_a_target_base
  assert planner.lead_preview > 1.0
  assert planner.lead_preview_action_time == pytest.approx(0.55 + planner.lead_preview)
  assert planner.output_a_target < planner.output_a_target_base
  assert (planner.output_a_target_base - planner.output_a_target) <= 0.08 + 1e-6
  assert planner.stock_e2e_a_state == pytest.approx(planner.output_a_target_base)
  assert planner.output_j_target_now <= 0.0
  traj_state["j0_override"] = None

  # 2-b) MPC 초기 가속도 x0[2]에 의존하는 궤적에서도 20프레임 동안 프리뷰가 재귀 누적(폭주)되지 않는지 검증
  traj_state["use_x0_a"] = True
  traj_state["jerk"] = -0.1  # 매 스텝 base만 미세하게 내려가는 상황
  planner.stock_e2e_a_state = -0.4
  planner.output_a_target = -0.4
  # 프리뷰 없이 10프레임 돌렸을 때의 기대 base와 비교하기 위해 초기 x0[2] 추적을 검증
  for _ in range(10):
    expected_x0 = planner.stock_e2e_a_state
    planner.update(make_sm(lead1=make_lead(tid=10, a_lead=-2.0)), carrot)
    assert planner.mpc.x0[2] == pytest.approx(expected_x0)
    assert (planner.output_a_target_base - planner.output_a_target) <= 0.08 + 1e-6
  traj_state["use_x0_a"] = False
  traj_state["jerk"] = -0.8

  # 3) 리드 트랙 교체(tid=10 -> 비감속 새 리드 tid=25): 이전 리드 프리뷰가 즉시 0으로 정리(이월 금지)
  planner.update(make_sm(lead1=make_lead(tid=25, a_lead=0.0)), carrot)
  assert planner.lead_preview == pytest.approx(0.0)
  assert planner.output_a_target == pytest.approx(planner.output_a_target_base)

  # 4) 리드 트랙 교체(tid=25 -> 급감속 끼어들기 tid=33): 감속 리드로 교체 시 즉시 프리뷰 유지/증가
  for _ in range(10):
    planner.update(make_sm(lead1=make_lead(tid=25, a_lead=-2.0)), carrot)
  prev_before_switch = planner.lead_preview
  assert prev_before_switch > 0.5
  planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.2)), carrot)
  assert planner.lead_preview >= prev_before_switch

  # 5) 프리뷰는 절대 가속을 증가시키지 않음 (미래 궤적이 상승하더라도 output_a_target <= base)
  traj_state["a0"], traj_state["jerk"] = 0.2, 0.8
  planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0)), carrot)
  assert planner.output_a_target <= planner.output_a_target_base + 1e-9
  traj_state["a0"], traj_state["jerk"] = -0.4, -0.8

  # 6) E2E 후보가 더 강한 감속(-2.0)을 원하면 E2E가 그대로 우선(프리뷰가 E2E에 이중 누적되지 않음)
  planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0), e2e_a=-2.0), carrot)
  assert planner.mpc.source == "e2e"
  assert planner.output_a_target == pytest.approx(-2.0)

  # 7) 데이터 단절(radarState invalid/not alive), 레이더->비전 전환(동일 슬롯/동일 ID 레이더 상실/lead1 비전 슬롯 전환),
  #    MPC 오류, 운전자 개입(gas/brake), 정차(standstill), 리드 소실 시 즉시 프리뷰와 트랙 ID 리셋
  for bad_kwargs in (
    {"radar_valid": False},
    {"radar_alive": False},
    {"gas": True},
    {"brake": True},
    {"standstill": True, "v_ego": 0.0},
    {"lead1": make_lead(status=False, radar=False, tid=-1, a_lead=0.0)},
    {"lead1": make_lead(status=True, radar=False, tid=-1, a_lead=-2.0)},
    {"lead1": make_lead(status=True, radar=False, tid=33, a_lead=-2.0)},
  ):
    for _ in range(5):
      planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0)), carrot)
    assert planner.lead_preview > 0.0
    planner.update(make_sm(**bad_kwargs), carrot)
    assert planner.lead_preview == pytest.approx(0.0)
    assert planner.output_a_target == pytest.approx(planner.output_a_target_base)
    assert planner._stock_e2e_preview_track_id == -1

  # 7-b) 활성 슬롯이 lead0(레이더) -> lead1(비전 전용)으로 전환돼도 이전 프리뷰/트랙 ID가 이월되지 않음
  for _ in range(5):
    planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0)), carrot)
  assert planner.lead_preview > 0.0
  traj_state["source"] = "lead1"
  planner.update(make_sm(
    lead1=make_lead(tid=55, d_rel=60.0, a_lead=0.0),
    lead2=make_lead(status=True, radar=False, tid=-1, d_rel=25.0, a_lead=-2.0),
  ), carrot)
  assert planner.lead_preview == pytest.approx(0.0)
  assert planner.output_a_target == pytest.approx(planner.output_a_target_base)
  assert planner._stock_e2e_preview_track_id == -1
  traj_state["source"] = "lead0"

  # 7-c) 동일 유효 레이더 리드(tid=33)가 감속 종료(aLeadK=0)하면 즉시 끊지 않고 rate_limit_preview로 완만 해제
  for _ in range(10):
    planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0)), carrot)
  warm_same_lead = planner.lead_preview
  assert warm_same_lead > 0.5
  planner.update(make_sm(lead1=make_lead(tid=33, a_lead=0.0)), carrot)
  assert 0.0 < planner.lead_preview < warm_same_lead
  assert planner._stock_e2e_preview_track_id == 33

  for _ in range(5):
    planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0)), carrot)
  assert planner.lead_preview > 0.0
  traj_state["solution_status"] = 4
  planner.update(make_sm(lead1=make_lead(tid=33, a_lead=-2.0)), carrot)
  assert planner.lead_preview == pytest.approx(0.0)
  assert planner._stock_e2e_preview_track_id == -1
  traj_state["solution_status"] = 0

  # 8) leadTwo(source='lead1')가 활성 리드일 때 leadTwo의 radarTrackId와 aLeadK 추적
  traj_state["source"] = "lead1"
  l1_far = make_lead(tid=10, d_rel=60.0, a_lead=0.0)
  l2_near = make_lead(tid=44, d_rel=25.0, a_lead=-2.2)
  for _ in range(5):
    planner.update(make_sm(lead1=l1_far, lead2=l2_near), carrot)
  assert planner.lead_preview > 0.3
  assert planner._stock_e2e_preview_track_id == 44
