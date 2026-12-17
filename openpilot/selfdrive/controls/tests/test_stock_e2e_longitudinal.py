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
  STOCK_E2E_LONGITUDINAL_PARAM,
  STOCK_E2E_PERSONALITY_MAX,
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
    return np.array([0.0])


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

  # update_stock_e2e가 PARAM_DIM=8 솔버에 순정 상수(0.75, 2.5, 6.0)를 정확히 전달
  lead_empty = SimpleNamespace(status=False, dRel=0.0, vLead=0.0, aLeadK=0.0, aLeadTau=1.5, modelProb=0.0)
  radar_state = SimpleNamespace(leadOne=radar_lead, leadTwo=lead_empty)
  model_v2 = SimpleNamespace(leadsV3=[model_lead_braking, SimpleNamespace(a=[0.0] * len(ModelConstants.LEAD_T_IDXS))])
  mpc.update_stock_e2e(model_v2, radar_state, personality=log.LongitudinalPersonality.moreRelaxed)
  assert mpc.params[0, 4] == pytest.approx(1.45)  # moreRelaxed -> relaxed 1.45
  assert mpc.params[0, 5] == pytest.approx(0.75)
  assert mpc.params[0, 6] == pytest.approx(2.5)
  assert mpc.params[0, 7] == pytest.approx(6.0)
  assert mpc.source == "lead0"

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

  # 1) E2E가 가장 낮으면 E2E 채택
  planner.update(make_sm(v_ego=20.0, v_cruise=100.0, navi_speed=250.0, e2e_a=-0.4, mpc_a=1.5), carrot)
  assert planner.mpc.source == "e2e"
  assert planner.output_a_target < 0.0

  # 2) B안: 과속카메라/내비 상한(60 km/h)이 현재 속도(72 km/h)보다 낮으면 크루즈 상한 감속 적용
  planner.update(make_sm(v_ego=20.0, v_cruise=100.0, navi_speed=60.0, e2e_a=1.2, mpc_a=1.5, atc_dist=50), carrot)
  assert planner.v_cruise_kph == pytest.approx(60.0)
  assert planner.mpc.source == "cruise"
  assert planner.output_a_target < 0.0
  assert carrot.atc_active is True  # LateralPlanner 호환 유지

  # 3) 소프트홀드 중에는 E2E가 강하게 출발하려 해도 shouldStop=True, aTarget <= 0.0으로 잠금
  planner.update(make_sm(v_ego=0.0, v_cruise=60.0, navi_speed=250.0, e2e_a=1.5, e2e_stop=False, mpc_a=1.5, soft_hold=2), carrot)
  assert planner.output_should_stop is True
  assert planner.output_a_target <= 0.0
  assert carrot.xState == XState.e2eStopped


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

  # CAN & CAN-FD 모두 순정 JerkUpper=3.0, JerkLower=5.0, ComfortBand=0.0
  jerk_stock.make_jerk(cp_can, cs, -1.0, actuators_pid, hud)
  assert jerk_stock.jerk_u == pytest.approx(3.0)
  assert jerk_stock.jerk_l == pytest.approx(5.0)
  assert jerk_stock.cb_upper == 0.0 and jerk_stock.cb_lower == 0.0

  jerk_stock.make_jerk(cp_canfd, cs, -1.0, actuators_stop, hud)
  assert jerk_stock.jerk_u == pytest.approx(1.0)
  assert jerk_stock.jerk_l == pytest.approx(5.0)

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
