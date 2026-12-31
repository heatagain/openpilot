import ast
import math
from functools import partial
from numbers import Number
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace as NS

import numpy as np
import pytest


class FakeParams:
  def __init__(self, initial=None):
    self.store = dict(initial or {})

  def get_bool(self, key):
    return bool(self.store.get(key, False))

  def get_int(self, key):
    return int(self.store.get(key, 0))

  def get_float(self, key):
    return float(self.store.get(key, 0.0))

  def get(self, key):
    return self.store.get(key)

  def put_bool(self, key, val):
    self.store[key] = bool(val)

  def put_int(self, key, val):
    self.store[key] = int(val)

  def put_int_nonblocking(self, key, val):
    self.store[key] = int(val)

  def remove(self, key):
    self.store.pop(key, None)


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
    hw.HARDWARE = NS(get_device_type=lambda: "pc")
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
      swag.cloudlog = NS(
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
      vipc_mod.VisionStreamType = NS()
      vipc_mod.VisionBuf = object
      msgq_pkg.visionipc = vipc_mod
      sys.modules["msgq"] = msgq_pkg
      sys.modules["msgq.visionipc"] = vipc_mod
    if "openpilot.cereal.messaging" not in sys.modules:
      from openpilot.cereal import log as _log

      def _new_message(service=None, size=None, **kwargs):
        dat = _log.Event.new_message()
        if service is not None:
          if size is None:
            dat.init(service)
          else:
            dat.init(service, size)
        return dat

      msg_mod = ModuleType("openpilot.cereal.messaging")
      msg_mod.PubMaster = object
      msg_mod.SubMaster = object
      msg_mod.new_message = _new_message
      msg_mod.log_from_bytes = lambda *a, **kw: NS()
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

from openpilot.cereal import car, log  # noqa: E402
from openpilot.common.constants import CV  # noqa: E402
from openpilot.common.realtime import DT_CTRL  # noqa: E402
from openpilot.selfdrive.car.voice_indicator import set_lane_change_blinkers  # noqa: E402
from openpilot.selfdrive.controls.lib.drive_helpers import (  # noqa: E402
  clip_curvature,
  get_lag_adjusted_curvature,
  laneless_curvature_smooth_tau,
)
from openpilot.selfdrive.controls.lib.latcontrol import MIN_LATERAL_CONTROL_SPEED  # noqa: E402
from openpilot.selfdrive.controls.lib.latcontrol_torque_v1 import (  # noqa: E402
  FRICTION_THRESHOLD,
  INTERP_SPEEDS,
  KP_INTERP,
  LatControlTorqueV1,
  STOCK10_LATERAL_EFFECTIVE_PARAM,
  STOCK10_LATERAL_SUPPORTED_PARAM,
  Stock10LatPID,
  VERSION,
  get_effective_stock10_lateral_mode,
  get_stock10_lateral_mode,
  is_stock10_lateral_drive_supported,
  is_stock10_lateral_enabled,
  is_stock10_lateral_supported,
  latch_stock10_lateral_mode,
  read_stock10_lateral_setting,
  resolve_stock10_lat_delay,
)
from openpilot.selfdrive.controls.lib.lateral_readiness import lateral_vehicle_parameters  # noqa: E402
from openpilot.selfdrive.controls.lib.steer_ratio import resolve_vehicle_model_steer_ratio  # noqa: E402
from openpilot.selfdrive.selfdrived.vehicle_faults import inhibit_faulted_controls  # noqa: E402
from opendbc.car.interfaces import CarInterfaceBase  # noqa: E402
from opendbc.car.vehicle_model import VehicleModel  # noqa: E402


def make_elantra_cp(lat_accel_factor=2.220, friction=0.1404, offset=0.0, deadzone=0.0, delay=0.1):
  cp = car.CarParams.new_message(
    brand='hyundai',
    carFingerprint='HYUNDAI_ELANTRA',
    steerRatio=15.4,
    wheelbase=2.7,
    mass=1350,
    rotationalInertia=2000,
    centerToFront=1.08,
    tireStiffnessFront=50000,
    tireStiffnessRear=50000,
    steerActuatorDelay=delay,
    steerLimitTimer=0.4,
  )
  tq = cp.lateralTuning.init('torque')
  tq.kp = 1.0
  tq.ki = 0.1
  tq.kf = 1.0
  tq.latAccelFactor = lat_accel_factor
  tq.latAccelOffset = offset
  tq.friction = friction
  tq.steeringAngleDeadzoneDeg = deadzone
  tq.useSteeringAngle = True
  return cp.as_reader()


def make_linear_ci(use_nnff=False, use_nnff_lite=False):
  return NS(
    use_nnff=use_nnff,
    use_nnff_lite=use_nnff_lite,
    torque_from_lateral_accel=lambda: partial(CarInterfaceBase.torque_from_lateral_accel_linear, None),
    get_pid_accel_limits=lambda *args: (-3.0, 2.0),
  )


def make_controller(monkeypatch, params_dict=None, **cp_kwargs):
  import openpilot.selfdrive.controls.lib.latcontrol_torque_v1 as mod
  fp = FakeParams(params_dict)
  monkeypatch.setattr(mod, 'Params', lambda: fp)
  cp = make_elantra_cp(**cp_kwargs)
  ci = make_linear_ci()
  vm = VehicleModel(cp)
  ctrl = LatControlTorqueV1(cp, ci, DT_CTRL)
  return ctrl, vm, fp


def test_supported_and_mode_gating():
  cp = make_elantra_cp()
  ci_ok = make_linear_ci()
  assert is_stock10_lateral_supported(cp, ci_ok) is True
  assert get_stock10_lateral_mode(FakeParams({}), cp, ci_ok) == 0
  assert is_stock10_lateral_enabled(FakeParams({}), cp, ci_ok) is False
  assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': 0}), cp, ci_ok) == 0
  assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': 1}), cp, ci_ok) == 1
  assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': 2}), cp, ci_ok) == 2
  assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': 3}), cp, ci_ok) == 3
  for invalid_mode in (-1, 0, 4, 9, True, 1.0, 2.5, "1", "1junk", "2.5", "bad", b"1"):
    assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': invalid_mode}), cp, ci_ok) == 0
    assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': invalid_mode}), cp, ci_ok) is False
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 0}), cp, ci_ok) is False
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 1}), cp, ci_ok) is True
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 2}), cp, ci_ok) is True
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 3}), cp, ci_ok) is True
  assert is_stock10_lateral_enabled(None, cp, ci_ok) is False

  # Stock10Lateral은 get() INT 변환 경로만 사용하며 get_int()를 절대 호출하지 않음
  def _forbid_get_int(_key):
    raise AssertionError("get_int must not be called for Stock10Lateral")

  for valid_mode in (1, 2, 3):
    strict_params = NS(get=lambda _key, v=valid_mode: v, get_int=_forbid_get_int)
    assert get_stock10_lateral_mode(strict_params, cp, ci_ok) == valid_mode
    assert is_stock10_lateral_enabled(strict_params, cp, ci_ok) is True

  # get() 예외 및 get() 미구현(get_int/get_bool 전용) 객체는 모두 OFF(0) 처리
  class BrokenGetParams:
    def get(self, _key):
      raise RuntimeError("read failed")

    def get_int(self, _key):
      return 1

    def get_bool(self, _key):
      return True

  no_get_params = NS(get_int=lambda _key: 1, get_bool=lambda _key: True)
  assert get_stock10_lateral_mode(BrokenGetParams(), cp, ci_ok) == 0
  assert is_stock10_lateral_enabled(BrokenGetParams(), cp, ci_ok) is False
  assert get_stock10_lateral_mode(no_get_params, cp, ci_ok) == 0
  assert is_stock10_lateral_enabled(no_get_params, cp, ci_ok) is False

  # NNFF / NNFFLite excluded
  assert is_stock10_lateral_supported(cp, make_linear_ci(use_nnff=True)) is False
  assert is_stock10_lateral_supported(cp, make_linear_ci(use_nnff_lite=True)) is False
  assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': 2}), cp, make_linear_ci(use_nnff=True)) == 0

  # Angle control excluded
  cp_angle = cp.as_builder()
  cp_angle.steerControlType = car.CarParams.SteerControlType.angle
  assert is_stock10_lateral_supported(cp_angle.as_reader(), ci_ok) is False

  # PID tuning excluded
  cp_pid = cp.as_builder()
  cp_pid.lateralTuning.init('pid')
  assert is_stock10_lateral_supported(cp_pid.as_reader(), ci_ok) is False

  # Non-linear (e.g., GM siglin/neural) excluded
  def fake_siglin(*_a, **_kw):
    return 0.0

  ci_nl = NS(use_nnff=False, use_nnff_lite=False, torque_from_lateral_accel=lambda: fake_siglin)
  assert is_stock10_lateral_supported(cp, ci_nl) is False


def test_stock10_lat_pid_matches_v1_antiwindup():
  pid = Stock10LatPID([INTERP_SPEEDS, KP_INTERP], 0.15, pos_limit=2.25, neg_limit=-2.25, rate=100)
  out = pid.update(error=5.0, speed=15.0, feedforward=1.0, freeze_integrator=False)
  assert out == pytest.approx(2.25)
  assert pid.i == pytest.approx(0.0)
  out_frozen = pid.update(error=0.5, speed=15.0, feedforward=0.0, freeze_integrator=True)
  assert pid.i == pytest.approx(0.0)
  assert out_frozen == pytest.approx(2.0 * 0.5)


def test_decel_corner_curvature_buffer_no_false_error(monkeypatch):
  ctrl, vm, _ = make_controller(monkeypatch, lat_accel_factor=2.25, friction=0.02)
  params = log.LiveParametersData.new_message()
  curv = 1.0 / 50.0
  v = 22.0 / 3.6
  angle_deg = -math.degrees(vm.get_steer_from_curvature(curv, v, 0.0))

  for step in range(120):
    if step >= 60:
      v = max(1.0, v - 1.0 * DT_CTRL)
      angle_deg = -math.degrees(vm.get_steer_from_curvature(curv, v, 0.0))
    cs = car.CarState.new_message(vEgo=v, steeringAngleDeg=angle_deg, steeringPressed=False)
    _, _, lac_log = ctrl.update(True, cs, vm, params, False, curv, None, False, lat_delay=0.3)
    assert lac_log.version == VERSION
    if step >= 60:
      assert abs(lac_log.error) < 1e-4
      assert abs(lac_log.p) < 1e-3
      assert abs(lac_log.desiredLateralJerk) < 1e-3


def test_always_lateral_reengage_prefills_buffer(monkeypatch):
  ctrl, vm, _ = make_controller(monkeypatch, lat_accel_factor=2.25, friction=0.02)
  params = log.LiveParametersData.new_message()
  v = 10.0

  for _ in range(50):
    cs = car.CarState.new_message(vEgo=v, steeringAngleDeg=-30.0, steeringPressed=False)
    ctrl.update(True, cs, vm, params, False, 0.015, None, False, lat_delay=0.3)

  for deg in np.linspace(-30.0, 0.0, 20):
    cs = car.CarState.new_message(vEgo=v, steeringAngleDeg=float(deg), steeringPressed=True)
    ctrl.update(False, cs, vm, params, False, 0.0, None, False, lat_delay=0.3)

  cs = car.CarState.new_message(vEgo=v, steeringAngleDeg=0.0, steeringPressed=False)
  steer, _, lac_log = ctrl.update(True, cs, vm, params, False, 0.0, None, False, lat_delay=0.3)
  assert abs(lac_log.error) < 1e-6
  assert abs(steer) < 0.05


def test_custom_params_ignore_kp_and_reset_one_to_zero(monkeypatch):
  ctrl, vm, fp = make_controller(
    monkeypatch,
    params_dict={
      'LateralTorqueCustom': 1,
      'LateralTorqueAccelFactor': 2250,
      'LateralTorqueFriction': 20,
      'LateralTorqueKpV': 999,
      'LateralTorqueKiV': 999,
      'LateralTorqueKf': 999,
    },
    lat_accel_factor=2.220,
    friction=0.1404,
  )
  assert ctrl.torque_params.latAccelFactor == pytest.approx(2.250)
  assert ctrl.torque_params.friction == pytest.approx(0.020)
  assert ctrl.pid.pos_limit == pytest.approx(2.250)
  assert ctrl.pid._k_p == [INTERP_SPEEDS, KP_INTERP]
  assert ctrl.pid._k_i == ([0], [0.15])

  fp.store['LateralTorqueCustom'] = 0
  cs = car.CarState.new_message(vEgo=15.0, steeringAngleDeg=0.0, steeringPressed=False)
  params = log.LiveParametersData.new_message()
  for _ in range(10):
    ctrl.update(True, cs, vm, params, False, 0.0, None, False, lat_delay=0.3)
  assert ctrl.torque_params.latAccelFactor == pytest.approx(2.220)
  assert ctrl.torque_params.friction == pytest.approx(0.1404)
  assert ctrl.pid.pos_limit == pytest.approx(2.220)


def test_friction_units_match_v1_lataccel_space(monkeypatch):
  ctrl, vm, _ = make_controller(monkeypatch, lat_accel_factor=2.25, friction=0.10, offset=0.0, deadzone=0.0)
  params = log.LiveParametersData.new_message()
  v = 20.0
  curv_err = FRICTION_THRESHOLD / (v ** 2)
  cs = car.CarState.new_message(vEgo=v, steeringAngleDeg=0.0, steeringPressed=False)
  ctrl.prev_active = True
  for i in range(ctrl.curvature_request_buffer_len):
    ctrl.curvature_request_buffer[i] = curv_err
  ctrl.jerk_filter.x = 0.0
  _, _, lac_log = ctrl.update(True, cs, vm, params, False, 0.0, None, False, lat_delay=0.3)
  assert lac_log.error == pytest.approx(FRICTION_THRESHOLD, abs=1e-4)
  assert lac_log.f == pytest.approx(0.10 * 2.25, abs=1e-3)


def test_nan_input_resets_jerk_filter_and_pid(monkeypatch):
  ctrl, vm, _ = make_controller(monkeypatch, lat_accel_factor=2.25, friction=0.02)
  params = log.LiveParametersData.new_message()
  cs = car.CarState.new_message(vEgo=20.0, steeringAngleDeg=5.0, steeringPressed=False)
  ctrl.jerk_filter.x = 1.23
  ctrl.pid.i = 0.45
  steer, angle, lac_log = ctrl.update(True, cs, vm, params, False, float('nan'), None, False, lat_delay=0.3)
  assert steer == 0.0
  assert angle == pytest.approx(5.0)
  assert lac_log.active is False
  assert ctrl.jerk_filter.x == 0.0
  assert ctrl.pid.i == 0.0

  steer2, _, lac_log2 = ctrl.update(True, cs, vm, params, False, 0.001, None, False, lat_delay=0.3)
  assert math.isfinite(steer2)
  assert math.isfinite(lac_log2.desiredLateralJerk)


def test_controlsd_state_control_recovers_after_nan_roll(monkeypatch):
  path = Path(__file__).parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  names = {'lateral_control_allowed', 'state_control'}
  nodes = [n for n in tree.body + cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  ns = {
    'math': math, 'np': np, 'time': __import__('time'), 'Number': Number, 'car': car, 'DT_CTRL': DT_CTRL, 'CV': CV,
    'MIN_LATERAL_CONTROL_SPEED': MIN_LATERAL_CONTROL_SPEED,
    'LaneChangeState': log.LaneChangeState, 'LaneChangeDirection': log.LaneChangeDirection,
    'ACTUATOR_FIELDS': tuple(car.CarControl.Actuators.schema.fields),
    'clip_curvature': clip_curvature, 'get_lag_adjusted_curvature': get_lag_adjusted_curvature,
    'laneless_curvature_smooth_tau': laneless_curvature_smooth_tau,
    'resolve_vehicle_model_steer_ratio': resolve_vehicle_model_steer_ratio,
    'lateral_vehicle_parameters': lateral_vehicle_parameters,
    'set_lane_change_blinkers': set_lane_change_blinkers,
    'inhibit_faulted_controls': inhibit_faulted_controls,
    'resolve_stock10_lat_delay': resolve_stock10_lat_delay,
    'STOCK10_LATERAL_EFFECTIVE_PARAM': STOCK10_LATERAL_EFFECTIVE_PARAM,
    'read_stock10_lateral_setting': read_stock10_lateral_setting,
    'CRAWL_LIMIT': 1.0,
    'entry_fresh': lambda *_a: False,
    'carrot_cruise_candidate': lambda *_a: None,
    'decel_only': lambda *_a: False,
    'cloudlog': NS(error=lambda msg: None),
  }
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), ns)

  ctrl_lat, vm, _ = make_controller(monkeypatch, lat_accel_factor=2.25, friction=0.02)
  cp = make_elantra_cp(lat_accel_factor=2.25, friction=0.02)

  class SM:
    frame = 1
    recv_frame = {'longitudinalPlan': 1}
    valid = {'liveDelay': True, 'liveTorqueParameters': False}

    def __init__(self):
      self.data = {
        'carState': car.CarState.new_message(vEgo=15.0, standstill=False, gearShifter='drive', latEnabled=True),
        'liveParameters': log.LiveParametersData.new_message(stiffnessFactor=1.0, steerRatio=15.4, angleOffsetDeg=0.0, roll=0.0),
        'liveTorqueParameters': log.LiveTorqueParametersData.new_message(useParams=False),
        'liveDelay': NS(lateralDelay=0.4345, status='estimated'),
        'longitudinalPlan': log.LongitudinalPlan.new_message(),
        'modelV2': log.ModelDataV2.new_message(),
        'lateralPlan': log.LateralPlan.new_message(useLaneLines=False),
        'carrotMan': NS(vTurnSpeed=100),
        'radarState': log.RadarState.new_message(),
        'selfdriveState': log.SelfdriveState.new_message(active=True, enabled=True),
        'onroadEvents': [],
      }
      self.data['modelV2'].action.desiredCurvature = 0.005

    def all_checks(self, _s):
      return False

    def __getitem__(self, k):
      return self.data[k]

  sm = SM()
  control = NS(
    CP=cp, CI=make_linear_ci(), sm=sm,
    params=FakeParams({'SteerActuatorDelay': 30, 'SteerRatioRate': 100, 'CustomSR': 0}),
    VM=vm, LaC=ctrl_lat,
    LoC=NS(reset=lambda: None, update=lambda *a, **kw: (0.0, 0.0, 0.0), long_control_state=0, parallax_trim=0.0, recent_gas_time=0.0),
    carrot_controls=NS(lat_suspend_control=lambda _cs, lat_active: lat_active),
    lateral_startup=NS(update=lambda *_a: True),
    lateral_started=True,
    px_steering=NS(select=lambda *_a: False, target=lambda *_a: 0.0, active=False),
    lead_entry=None,
    ready_follow=NS(update=lambda *_a: None),
    is_vw_meb=False,
    steer_limited_by_safety=False,
    curvature=0.0,
    desired_curvature=0.0,
    stock10_lat_mode=2,
    stock10_lat=True,
  )

  # 정상 프레임
  cc0, lac0 = ns['state_control'](control)
  assert cc0.latActive is True and math.isfinite(control.desired_curvature) and abs(cc0.actuators.torque) > 0.0

  # NaN roll 1프레임 주입
  sm.data['liveParameters'].roll = float('nan')
  cc_nan, _ = ns['state_control'](control)
  assert math.isfinite(control.desired_curvature)
  assert cc_nan.actuators.torque == 0.0

  # 정상 복귀 직후 즉시 조향 토크 회복
  sm.data['liveParameters'].roll = 0.0
  for _ in range(5):
    cc_rec, lac_rec = ns['state_control'](control)
  assert cc_rec.latActive is True
  assert math.isfinite(control.desired_curvature)
  assert lac_rec.active is True
  assert abs(cc_rec.actuators.torque) > 0.01


def test_effective_mode_latch_and_card_call_order():
  cp = make_elantra_cp()
  ci_ok = make_linear_ci()
  ci_nnff = make_linear_ci(use_nnff=True)

  # 누락/손상 시 Stock10Lateral로 폴백 금지
  assert get_effective_stock10_lateral_mode(FakeParams({'Stock10Lateral': 3})) == 0
  for bad_eff in (None, -1, 0, 4, 9, True, 2.5, "3", "3junk"):
    store = {'Stock10Lateral': 3}
    if bad_eff is not None:
      store[STOCK10_LATERAL_EFFECTIVE_PARAM] = bad_eff
    assert get_effective_stock10_lateral_mode(FakeParams(store)) == 0

  # get_int 미호출 보장
  def _forbid_get_int(_key):
    raise AssertionError("get_int must not be called for Stock10LateralEffective")

  for mode in (1, 2, 3):
    assert get_effective_stock10_lateral_mode(NS(get=lambda _k, m=mode: m, get_int=_forbid_get_int)) == mode

  # 첫 시동 래치 -> Stock10LateralSupported=True 고정 + 주행 중 설정 변경 시 실시간 Effective 갱신
  fp = FakeParams({'Stock10Lateral': 3})
  assert latch_stock10_lateral_mode(fp, cp, ci_ok) == 3
  assert fp.store[STOCK10_LATERAL_SUPPORTED_PARAM] is True
  assert fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 3
  assert is_stock10_lateral_drive_supported(fp, cp, ci_ok) is True
  fp.store['Stock10Lateral'] = 1
  assert latch_stock10_lateral_mode(fp, cp, ci_ok) == 1
  assert fp.store[STOCK10_LATERAL_SUPPORTED_PARAM] is True
  assert fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 1

  # 손상된 래치값은 재래치
  fp_bad = FakeParams({'Stock10Lateral': 2, STOCK10_LATERAL_EFFECTIVE_PARAM: 'bad'})
  assert latch_stock10_lateral_mode(fp_bad, cp, ci_ok) == 2
  assert fp_bad.store[STOCK10_LATERAL_SUPPORTED_PARAM] is True
  assert fp_bad.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 2

  # 주행 중 NNFF/NNFFLite 변경 + controlsd/card 재시작 시 지원 여부 및 래치값 일관 유지
  ci_nnff_lite = make_linear_ci(use_nnff_lite=True)
  fp_live_nnff = FakeParams({'Stock10Lateral': 3})
  assert latch_stock10_lateral_mode(fp_live_nnff, cp, ci_ok) == 3
  assert is_stock10_lateral_drive_supported(fp_live_nnff, cp, ci_nnff_lite) is True
  assert get_effective_stock10_lateral_mode(fp_live_nnff, cp, ci_nnff_lite) == 3
  assert get_effective_stock10_lateral_mode(fp_live_nnff, cp, ci_nnff) == 3
  assert latch_stock10_lateral_mode(fp_live_nnff, cp, ci_nnff) == 3
  assert fp_live_nnff.store[STOCK10_LATERAL_SUPPORTED_PARAM] is True
  assert fp_live_nnff.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 3

  # 신규 주행 시작 시 NNFF/NNFFLite ON이면 Supported=False + 0 래치, 이후 NNFF 꺼져도 재시작 시 0 유지
  for ci_start_nnff in (ci_nnff, ci_nnff_lite):
    fp_start = FakeParams({'Stock10Lateral': 3})
    assert latch_stock10_lateral_mode(fp_start, cp, ci_start_nnff) == 0
    assert fp_start.store[STOCK10_LATERAL_SUPPORTED_PARAM] is False
    assert fp_start.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 0
    assert is_stock10_lateral_drive_supported(fp_start, cp, ci_ok) is False
    assert get_effective_stock10_lateral_mode(fp_start, cp, ci_ok) == 0
    assert latch_stock10_lateral_mode(fp_start, cp, ci_ok) == 0

  # 정적 미지원 차종(각도 제어/비선형)은 기존 Supported=True / Effective=3이어도 항상 False / 0 강제
  cp_angle = cp.as_builder()
  cp_angle.steerControlType = car.CarParams.SteerControlType.angle
  fp_static = FakeParams({'Stock10Lateral': 3, STOCK10_LATERAL_SUPPORTED_PARAM: True, STOCK10_LATERAL_EFFECTIVE_PARAM: 3})
  assert latch_stock10_lateral_mode(fp_static, cp_angle.as_reader(), ci_ok) == 0
  assert fp_static.store[STOCK10_LATERAL_SUPPORTED_PARAM] is False
  assert fp_static.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 0
  assert is_stock10_lateral_drive_supported(fp_static, cp_angle.as_reader(), ci_ok) is False
  assert get_effective_stock10_lateral_mode(fp_static, cp_angle.as_reader(), ci_ok) == 0

  def fake_siglin(*_a, **_kw):
    return 0.0

  ci_nl = NS(use_nnff=False, use_nnff_lite=False, torque_from_lateral_accel=lambda: fake_siglin)
  fp_nl = FakeParams({'Stock10Lateral': 3, STOCK10_LATERAL_SUPPORTED_PARAM: True, STOCK10_LATERAL_EFFECTIVE_PARAM: 3})
  assert latch_stock10_lateral_mode(fp_nl, cp, ci_nl) == 0
  assert fp_nl.store[STOCK10_LATERAL_SUPPORTED_PARAM] is False
  assert fp_nl.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 0
  assert get_effective_stock10_lateral_mode(fp_nl, cp, ci_nl) == 0

  # card.py가 put("CarParams", cp_bytes) 직전에 latch_stock10_lateral_mode 호출 확인
  card_path = Path(__file__).parents[2] / 'car' / 'card.py'
  card_tree = ast.parse(card_path.read_text(encoding='utf-8'))
  car_cls = next(n for n in card_tree.body if isinstance(n, ast.ClassDef) and n.name == 'Car')
  init_fn = next(n for n in car_cls.body if isinstance(n, ast.FunctionDef) and n.name == '__init__')
  latch_line = None
  put_cp_line = None
  for node in ast.walk(init_fn):
    if isinstance(node, ast.Call):
      if isinstance(node.func, ast.Name) and node.func.id == 'latch_stock10_lateral_mode':
        latch_line = node.lineno
      if isinstance(node.func, ast.Attribute) and node.func.attr == 'put' and node.args:
        if isinstance(node.args[0], ast.Constant) and node.args[0].value == 'CarParams':
          put_cp_line = node.lineno
  assert latch_line is not None and put_cp_line is not None and latch_line < put_cp_line


def test_laneless_smooth_tau_and_resolve_delay():
  # Default (stock10_lat=False, 모드 0/1) unchanged
  assert laneless_curvature_smooth_tau(10.0, 0.0, 0.0) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(2.0, 0.0, 0.0) == pytest.approx(0.26)
  assert laneless_curvature_smooth_tau(2.0, 0.02, 0.0) == pytest.approx(0.10)

  # 모드 2: 30 km/h 이상 0.03s, 11 km/h 이하 직진 0.26s, 저속 급커브 0.10s -> 30 km/h 0.03s 연속 수렴
  assert laneless_curvature_smooth_tau(30.0 / 3.6, 0.0, 0.0, stock10_lat_mode=2) == pytest.approx(0.03)
  assert laneless_curvature_smooth_tau(15.0, 0.0, 0.0, stock10_lat_mode=2) == pytest.approx(0.03)
  assert laneless_curvature_smooth_tau(2.0, 0.0, 0.0, stock10_lat_mode=2) == pytest.approx(0.26)
  assert laneless_curvature_smooth_tau(2.0, 0.02, 0.0, stock10_lat_mode=2) == pytest.approx(0.10)
  mid = laneless_curvature_smooth_tau(20.0 / 3.6, 0.0, 0.0, stock10_lat_mode=2)
  assert 0.03 < mid < 0.26
  mid_curve = laneless_curvature_smooth_tau(20.0 / 3.6, 0.02, 0.0, stock10_lat_mode=2)
  assert 0.03 < mid_curve < 0.10

  # 기존 keyword 호환 (stock10_lat=True -> mode 2)
  assert laneless_curvature_smooth_tau(15.0, 0.0, 0.0, stock10_lat=True) == pytest.approx(0.03)

  # 모드 3: 전 속도 0.0s
  for v in (1.0, 2.0, 20.0 / 3.6, 30.0 / 3.6, 25.0):
    assert laneless_curvature_smooth_tau(v, 0.0, 0.0, stock10_lat_mode=3) == pytest.approx(0.0)
    assert laneless_curvature_smooth_tau(v, 0.02, 0.0, stock10_lat_mode=3) == pytest.approx(0.0)

  # clip_curvature 모드 3: 저속에서도 횡가속도 상한 3.0 m/s^2 고정, 기본값은 4.5 m/s^2 유지
  v = 10.0
  curv_raw = 0.045  # 4.5 m/s^2 at 10 m/s
  c_default, lim_default = clip_curvature(v, curv_raw, curv_raw, 0.0)
  c_full, lim_full = clip_curvature(v, curv_raw, curv_raw, 0.0, stock10_max_lat_accel=True)
  assert c_default == pytest.approx(0.045) and not lim_default
  assert c_full == pytest.approx(0.030) and bool(lim_full) is True

  # custom_delay > 0 우선, 0일 때 liveDelay, 둘 다 없으면 steerActuatorDelay + 0.2
  cp = make_elantra_cp(delay=0.1)
  ld_ok = NS(lateralDelay=0.4345, status='estimated')
  assert resolve_stock10_lat_delay(cp, ld_ok, True, 0.30) == pytest.approx(0.30)
  assert resolve_stock10_lat_delay(cp, ld_ok, True, 0.0) == pytest.approx(0.4345)
  ld_bad = NS(lateralDelay=0.4345, status='invalid')
  assert resolve_stock10_lat_delay(cp, ld_bad, True, 0.0) == pytest.approx(0.30)


def test_mode3_ignore_custom_params_uses_live_torque(monkeypatch):
  ctrl, _, fp = make_controller(
    monkeypatch,
    params_dict={
      'LateralTorqueCustom': 1,
      'LateralTorqueAccelFactor': 2250,
      'LateralTorqueFriction': 20,
    },
    lat_accel_factor=2.220,
    friction=0.1404,
  )
  # ignore_custom_params=True 로 별도 인스턴스 생성
  import openpilot.selfdrive.controls.lib.latcontrol_torque_v1 as mod
  monkeypatch.setattr(mod, 'Params', lambda: fp)
  cp = make_elantra_cp(lat_accel_factor=2.220, friction=0.1404)
  ctrl3 = LatControlTorqueV1(cp, make_linear_ci(), DT_CTRL, ignore_custom_params=True)
  assert ctrl3.torque_params.latAccelFactor == pytest.approx(2.220)
  assert ctrl3.torque_params.friction == pytest.approx(0.1404)
  assert ctrl3.lateralTorqueCustom == 0

  ctrl3.update_live_torque_params(2.072, -0.118, 0.106)
  ctrl3._refresh_custom_params()
  assert ctrl3.torque_params.latAccelFactor == pytest.approx(2.072)
  assert ctrl3.torque_params.latAccelOffset == pytest.approx(-0.118)
  assert ctrl3.torque_params.friction == pytest.approx(0.106)
  # 저장된 사용자 설정은 무변경
  assert fp.store['LateralTorqueCustom'] == 1
  assert fp.store['LateralTorqueAccelFactor'] == 2250
  assert fp.store['LateralTorqueFriction'] == 20
  # 기본 모드 인스턴스는 여전히 수동 설정 유지
  assert ctrl.torque_params.latAccelFactor == pytest.approx(2.250)


def test_controlsd_mode3_full_pipeline_and_mode01_nonregression(monkeypatch):
  path = Path(__file__).parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  names = {'lateral_control_allowed', 'state_control'}
  nodes = [n for n in tree.body + cls.body if isinstance(n, ast.FunctionDef) and n.name in names]
  ns = {
    'math': math, 'np': np, 'time': __import__('time'), 'Number': Number, 'car': car, 'DT_CTRL': DT_CTRL, 'CV': CV,
    'MIN_LATERAL_CONTROL_SPEED': MIN_LATERAL_CONTROL_SPEED,
    'LaneChangeState': log.LaneChangeState, 'LaneChangeDirection': log.LaneChangeDirection,
    'ACTUATOR_FIELDS': tuple(car.CarControl.Actuators.schema.fields),
    'clip_curvature': clip_curvature, 'get_lag_adjusted_curvature': get_lag_adjusted_curvature,
    'laneless_curvature_smooth_tau': laneless_curvature_smooth_tau,
    'resolve_vehicle_model_steer_ratio': resolve_vehicle_model_steer_ratio,
    'lateral_vehicle_parameters': lateral_vehicle_parameters,
    'set_lane_change_blinkers': set_lane_change_blinkers,
    'inhibit_faulted_controls': inhibit_faulted_controls,
    'resolve_stock10_lat_delay': resolve_stock10_lat_delay,
    'STOCK10_LATERAL_EFFECTIVE_PARAM': STOCK10_LATERAL_EFFECTIVE_PARAM,
    'read_stock10_lateral_setting': read_stock10_lateral_setting,
    'CRAWL_LIMIT': 1.0,
    'entry_fresh': lambda *_a: False,
    'carrot_cruise_candidate': lambda *_a: None,
    'decel_only': lambda *_a: False,
    'cloudlog': NS(error=lambda msg: None),
  }
  exec(compile(ast.Module(body=nodes, type_ignores=[]), str(path), 'exec'), ns)

  def run_mode(mode, live_delay_valid=True, des_curv=0.045, use_lane_lines=True):
    recorded_delays = []
    cp = make_elantra_cp(lat_accel_factor=2.220, friction=0.1404, delay=0.1)
    vm = VehicleModel(cp)
    fake_lac = NS(
      reset=lambda: None,
      update_live_torque_params=lambda *_a: None,
      update=lambda *_a, **kw: (recorded_delays.append(kw.get('lat_delay')), (0.1, 0.0, log.ControlsState.LateralTorqueState.new_message()))[1],
    )
    lat_plan = log.LateralPlan.new_message(useLaneLines=use_lane_lines)
    lat_plan.curvatures = [0.002] * 17
    lat_plan.psis = [0.0] * 17
    lat_plan.distances = np.linspace(0.0, 20.0, 17).tolist()
    mv2 = log.ModelDataV2.new_message()
    mv2.action.desiredCurvature = des_curv

    class SM:
      frame = 1
      recv_frame = {'longitudinalPlan': 1}
      valid = {'liveDelay': live_delay_valid, 'liveTorqueParameters': False}
      data = {
        'carState': car.CarState.new_message(vEgo=10.0, standstill=False, gearShifter='drive', latEnabled=True),
        'liveParameters': log.LiveParametersData.new_message(stiffnessFactor=1.0, steerRatio=16.0, angleOffsetDeg=0.0, roll=0.0),
        'liveTorqueParameters': log.LiveTorqueParametersData.new_message(useParams=False),
        'liveDelay': NS(lateralDelay=0.4345, status='estimated'),
        'longitudinalPlan': log.LongitudinalPlan.new_message(),
        'modelV2': mv2,
        'lateralPlan': lat_plan,
        'carrotMan': NS(vTurnSpeed=100),
        'radarState': log.RadarState.new_message(),
        'selfdriveState': log.SelfdriveState.new_message(active=True, enabled=True),
        'onroadEvents': [],
      }

      def all_checks(self, _s):
        return False

      def __getitem__(self, k):
        return self.data[k]

    control = NS(
      CP=cp, CI=make_linear_ci(), sm=SM(),
      params=FakeParams({'SteerActuatorDelay': 30, 'SteerRatioRate': 89, 'CustomSR': 140, 'UseLaneLineCurveSpeed': 10, 'LatSmoothSec': 18}),
      VM=vm, LaC=fake_lac,
      LoC=NS(reset=lambda: None, update=lambda *a, **kw: (0.0, 0.0, 0.0), long_control_state=0, parallax_trim=0.0, recent_gas_time=0.0),
      carrot_controls=NS(lat_suspend_control=lambda _cs, lat_active: lat_active),
      lateral_startup=NS(update=lambda *_a: True),
      lateral_started=True,
      px_steering=NS(select=lambda *_a: False, target=lambda *_a: 0.0, active=False),
      lead_entry=None,
      ready_follow=NS(update=lambda *_a: None),
      is_vw_meb=False,
      steer_limited_by_safety=False,
      curvature=0.0,
      desired_curvature=0.0,
      stock10_lat_mode=mode,
      stock10_lat=(mode > 0),
    )
    ns['state_control'](control)
    return control, vm, recorded_delays

  # 모드 3: SteerRatioRate/CustomSR 무시, lanefull 차단, 0.0s 스무딩, 3.0 m/s^2 클램프, liveDelay 사용
  c3, vm3, d3 = run_mode(3, live_delay_valid=True, des_curv=0.045, use_lane_lines=True)
  assert vm3.sR == pytest.approx(16.0)
  assert c3.lanefull_mode_enabled is False
  assert d3 == [pytest.approx(0.4345)]
  assert c3.desired_curvature == pytest.approx(0.0005)  # jerk limit from 0.0: 5.0 / 100 * 0.01 = 0.0005

  # 모드 3 liveDelay 무효 시 CP.steerActuatorDelay + 0.2 폴백 (SteerActuatorDelay=30 무시)
  _, _, d3_fb = run_mode(3, live_delay_valid=False, des_curv=0.045, use_lane_lines=False)
  assert d3_fb == [pytest.approx(0.30)]

  # 모드 3 횡가속도 3.0 m/s^2 상한 직접 확인 (prev=0.045에서 시작)
  cp = make_elantra_cp(delay=0.1)
  vm = VehicleModel(cp)
  c3_cap, vm3_cap, _ = run_mode(3, live_delay_valid=True, des_curv=0.045, use_lane_lines=False)
  c3_cap.desired_curvature = 0.045
  ns['state_control'](c3_cap)
  assert c3_cap.desired_curvature == pytest.approx(0.030)

  # 모드 0/1 비회귀: CustomSR 적용, lanefull 허용, 모드 1은 SteerActuatorDelay(0.30s) 우선
  c0, vm0, d0 = run_mode(0, live_delay_valid=True, des_curv=0.045, use_lane_lines=True)
  assert vm0.sR == pytest.approx(14.0)
  assert c0.lanefull_mode_enabled is True
  assert d0 == [None]

  c1, vm1, d1 = run_mode(1, live_delay_valid=True, des_curv=0.045, use_lane_lines=True)
  assert vm1.sR == pytest.approx(14.0)
  assert c1.lanefull_mode_enabled is True
  assert d1 == [pytest.approx(0.30)]


def test_modeld_mode3_helpers_and_branches():
  modeld_path = Path(__file__).parents[2] / 'modeld' / 'modeld.py'
  source = modeld_path.read_text(encoding='utf-8')
  tree = ast.parse(source)
  fn = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'resolve_modeld_stock10_full_delay')
  ns = {'resolve_stock10_lat_delay': resolve_stock10_lat_delay}
  exec(compile(ast.Module(body=[fn], type_ignores=[]), str(modeld_path), 'exec'), ns)

  cp = make_elantra_cp(delay=0.1)
  ld_ok = NS(lateralDelay=0.4345, status='estimated')
  ld_bad = NS(lateralDelay=0.4345, status='invalid')
  assert ns['resolve_modeld_stock10_full_delay'](cp, ld_ok, True) == pytest.approx(0.4345)
  assert ns['resolve_modeld_stock10_full_delay'](cp, ld_bad, True) == pytest.approx(0.30)
  assert ns['resolve_modeld_stock10_full_delay'](cp, ld_ok, False) == pytest.approx(0.30)

  # Check the first inference after leaving mode 3, before postprocessing.
  assert 'stock10_lat_mode = 0 if demo else get_effective_stock10_lateral_mode(params)' in source
  poll = next(n for n in ast.walk(tree) if isinstance(n, ast.If) and ast.unparse(n.test) == 'not demo'
              and 'new_stock10_mode' in ast.unparse(n))
  assert source.index('sm.update(0)') < source.index('new_stock10_mode =') < source.index('lat_action_t =')
  for manual, expected in ((30, 0.48), (0, 0.61)):
    env = dict(demo=False, stock10_lat_mode=3, stock10_lat_full=True, lat_delay_dynamic=0.43,
               get_effective_stock10_lateral_mode=lambda p: 1, sm={'liveDelay': NS(lateralDelay=0.43)},
               params=FakeParams({'SteerActuatorDelay': manual, 'LatSmoothSec': 18}))
    exec(compile(ast.Module([poll], []), 'modeld.py', 'exec'), env)
    assert not env['stock10_lat_full'] and env['lat_delay_dynamic'] == pytest.approx(expected)
  assert 'new_stock10_mode = get_effective_stock10_lateral_mode(params)' in source
  assert 'if was_full and not stock10_lat_full:' in source
  assert 'stock10_lat_full = (stock10_lat_mode == 3)' in source
  assert 'lat_smooth_seconds_dynamic, y_std_1s, lat_smooth_extra = 0.0, 0.0, 0.0' in source
  assert 'if not sm["carControl"].latActive or not math.isfinite(prev_action.desiredCurvature):' in source
  assert 'prev_action.desiredCurvature = cur_curv if math.isfinite(cur_curv) else 0.0' in source
  assert 'get_lat_smooth_seconds_dynamic(' in source

  # smooth_value tau=0 NaN 오염 차단 & get_action_from_model 복구 확인
  from openpilot.selfdrive.controls.lib.drive_helpers import smooth_value
  from openpilot.selfdrive.modeld.constants import ModelConstants, Plan
  assert smooth_value(0.005, float('nan'), 0.0) == pytest.approx(0.005)
  assert math.isnan(smooth_value(0.005, float('nan'), 0.1))

  action_names = {'get_action_from_model', 'get_accel_from_plan', 'get_curvature_from_plan',
                  'curv_from_psis', 'LONG_SMOOTH_SECONDS', 'MIN_LAT_CONTROL_SPEED'}
  action_body = [n for n in tree.body if
                 (isinstance(n, ast.FunctionDef) and n.name in action_names) or
                 (isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id in action_names for t in n.targets))]
  action_ns = {
    'np': np, 'ModelConstants': ModelConstants, 'Plan': Plan, 'log': log,
    'smooth_value': smooth_value,
    'get_accel_from_plan': lambda *_a, **_kw: (0.0, False, 0.0, 0.0),
    'get_curvature_from_plan': lambda *_a, **_kw: 0.0,
  }
  exec(compile(ast.Module(body=action_body, type_ignores=[]), str(modeld_path), 'exec'), action_ns)
  plan = np.zeros((1, ModelConstants.IDX_N, ModelConstants.PLAN_WIDTH))
  output = {'plan': plan, 'action': np.array([[0.5, 0.0]])}
  prev_nan = NS(desiredCurvature=float('nan'), desiredAcceleration=0.0, desiredVelocity=10.0)
  recovered = action_ns['get_action_from_model'](output, prev_nan, 0.3, 0.4, 10.0, 0.0, 0.05)
  assert recovered.desiredCurvature == pytest.approx(0.005)
  # tau > 0 기존 동작 유지 (유한한 prev에서 지수 평활)
  prev_ok = NS(desiredCurvature=0.001, desiredAcceleration=0.0, desiredVelocity=10.0)
  smoothed = action_ns['get_action_from_model'](output, prev_ok, 0.3, 0.4, 10.0, 0.1, 0.05)
  assert smoothed.desiredCurvature == pytest.approx(smooth_value(0.005, 0.001, 0.1))


def test_controlsd_live_mode_switching_0_1_2_3(monkeypatch):
  path = Path(__file__).parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  sync_fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_sync_stock10_lateral_mode')
  ns = {
    'STOCK10_LATERAL_EFFECTIVE_PARAM': STOCK10_LATERAL_EFFECTIVE_PARAM,
    'read_stock10_lateral_setting': read_stock10_lateral_setting,
  }
  exec(compile(ast.Module(body=[sync_fn], type_ignores=[]), str(path), 'exec'), ns)

  ctrl10, _, fp = make_controller(
    monkeypatch,
    params_dict={
      'Stock10Lateral': 0,
      'LateralTorqueCustom': 1,
      'LateralTorqueAccelFactor': 2250,
      'LateralTorqueFriction': 20,
    },
    lat_accel_factor=2.220,
    friction=0.1404,
  )
  stock_resets = []
  stock_live = []
  fake_stock = NS(
    reset=lambda: stock_resets.append(1),
    update_live_torque_params=lambda *a: stock_live.append(a),
  )
  control = NS(
    params=fp,
    stock10_lat_supported=True,
    stock10_lat_mode=0,
    stock10_lat=False,
    LaC_stock=fake_stock,
    LaC_stock10=ctrl10,
    LaC=fake_stock,
    steer_limited_by_safety=True,
  )
  sync = lambda force=False: ns['_sync_stock10_lateral_mode'](control, force=force)

  # 모드 0에서 수신한 liveTorqueParameters를 양쪽 모두 캐시
  ctrl10.update_live_torque_params(2.072, -0.118, 0.106)
  fake_stock.update_live_torque_params(2.072, -0.118, 0.106)
  assert ctrl10.torque_params.latAccelFactor == pytest.approx(2.250)  # custom=1 유지

  # 0 -> 1: LaC_stock10 전환 + reset + Effective=1 + 수동 2250/20 유지
  ctrl10.pid.i = 0.5
  fp.store['Stock10Lateral'] = 1
  sync()
  assert control.LaC is ctrl10 and control.stock10_lat_mode == 1 and control.stock10_lat is True
  assert fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 1
  assert ctrl10.pid.i == 0.0
  assert ctrl10.torque_params.latAccelFactor == pytest.approx(2.250)
  assert ctrl10.torque_params.friction == pytest.approx(0.020)

  # 1 -> 2 -> 1: pid/jerk 리셋 없이 범프리스
  ctrl10.pid.i = 0.33
  ctrl10.jerk_filter.x = 0.44
  # Lost async write and stale Effective value must recover without a reset.
  for stale in (None, 0, True, 3):
    fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] = stale
    sync()
    assert type(fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM]) is int
    assert fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 1
    assert ctrl10.pid.i == pytest.approx(0.33) and ctrl10.jerk_filter.x == pytest.approx(0.44)
  fp.store['Stock10Lateral'] = 2
  sync()
  assert control.stock10_lat_mode == 2 and fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 2
  assert ctrl10.pid.i == pytest.approx(0.33) and ctrl10.jerk_filter.x == pytest.approx(0.44)
  fp.store['Stock10Lateral'] = 1
  sync()
  assert control.stock10_lat_mode == 1 and ctrl10.pid.i == pytest.approx(0.33)

  # 1 -> 3: 캐시된 liveTorqueParameters(2.072/-0.118/0.106) 즉시 적용 + pid/jerk 리셋
  fp.store['Stock10Lateral'] = 3
  sync()
  assert control.stock10_lat_mode == 3 and fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 3
  assert ctrl10.pid.i == 0.0 and ctrl10.jerk_filter.x == 0.0
  assert ctrl10.torque_params.latAccelFactor == pytest.approx(2.072)
  assert ctrl10.torque_params.latAccelOffset == pytest.approx(-0.118)
  assert ctrl10.torque_params.friction == pytest.approx(0.106)

  # 3 -> 2: 수동 2250/20 즉시 복구 + pid/jerk 리셋
  ctrl10.pid.i = 0.25
  ctrl10.jerk_filter.x = 0.55
  fp.store['Stock10Lateral'] = 2
  sync()
  assert control.stock10_lat_mode == 2 and fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 2
  assert ctrl10.pid.i == 0.0 and ctrl10.jerk_filter.x == 0.0
  assert ctrl10.torque_params.latAccelFactor == pytest.approx(2.250)
  assert ctrl10.torque_params.friction == pytest.approx(0.020)

  # 2 -> 0: LaC_stock 복귀 + reset + steer_limited_by_safety 클리어
  control.steer_limited_by_safety = True
  fp.store['Stock10Lateral'] = 0
  sync()
  assert control.LaC is fake_stock and control.stock10_lat_mode == 0 and control.stock10_lat is False
  assert fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 0
  assert len(stock_resets) == 1 and control.steer_limited_by_safety is False

  # 잘못된 값(9 / "1junk") -> 0 안전 복귀
  fp.store['Stock10Lateral'] = 1
  sync()
  assert control.stock10_lat_mode == 1
  for bad in (9, "1junk"):
    fp.store['Stock10Lateral'] = 2
    sync()
    fp.store['Stock10Lateral'] = bad
    sync()
    assert control.stock10_lat_mode == 0 and control.LaC is fake_stock


def test_live_switch_to_stock_applies_custom_params_on_first_frame(monkeypatch):
  import openpilot.selfdrive.controls.lib.latcontrol_torque as stock_mod
  import openpilot.selfdrive.controls.lib.latcontrol_torque_v1 as v1_mod
  fp = FakeParams({
    'Stock10Lateral': 1, 'Stock10LateralSupported': True, 'LateralTorqueCustom': 1,
    'LateralTorqueAccelFactor': 2250, 'LateralTorqueFriction': 20,
    'LateralTorqueKpV': 130, 'LateralTorqueKiV': 20, 'LateralTorqueKf': 85,
  })
  monkeypatch.setattr(stock_mod, 'Params', lambda: fp)
  monkeypatch.setattr(v1_mod, 'Params', lambda: fp)
  src = (Path(__file__).resolve().parents[1] / 'controlsd.py').read_text(encoding='utf-8')
  fn = next(n for c in ast.parse(src).body if isinstance(c, ast.ClassDef) and c.name == 'Controls'
            for n in c.body if isinstance(n, ast.FunctionDef) and n.name == '_sync_stock10_lateral_mode')
  ns = dict(vars(v1_mod))
  exec(compile(ast.Module([fn], []), 'controlsd.py', 'exec'), ns)
  sync = ns['_sync_stock10_lateral_mode']

  cp, ci = make_elantra_cp(), make_linear_ci()
  stock = stock_mod.LatControlTorque(cp, ci)
  ctrl = NS(params=fp, stock10_lat_supported=True, stock10_lat_mode=0, stock10_lat=False,
            steer_limited_by_safety=False, LaC_stock=stock, LaC_stock10=v1_mod.LatControlTorqueV1(cp, ci), LaC=stock)
  sync(ctrl, force=True)
  assert ctrl.LaC is ctrl.LaC_stock10

  fp.store['Stock10Lateral'] = 0
  sync(ctrl)
  assert ctrl.LaC is stock
  cs = NS(vEgo=14.0, steeringAngleDeg=5.0, steeringPressed=False, steeringRateDeg=0.0, aEgo=0.0)
  stock.update(True, cs, VehicleModel(cp), NS(angleOffsetDeg=0.0, roll=0.0), False, 0.0, None, False)
  assert stock.torque_params.latAccelFactor == pytest.approx(2.25)
  assert stock.torque_params.friction == pytest.approx(0.02)
  assert stock.pid.k_f == pytest.approx(0.85)


def test_controlsd_publish_steer_limited_gated_by_stock10_lat():
  path = Path(__file__).parents[1] / 'controlsd.py'
  tree = ast.parse(path.read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  publish = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'publish')
  sent = {}

  ns = {
    'CV': NS(KPH_TO_MS=1 / 3.6, MS_TO_KPH=3.6),
    'DT_CTRL': DT_CTRL,
    'car': car,
    'log': log,
    'State': log.SelfdriveState.OpenpilotState,
    'STEER_ANGLE_SATURATION_THRESHOLD': 3.0,
    'LAT_CURVATURE_SATURATION_ACCEL': 0.1,
    'messaging': NS(new_message=lambda k: log.Event.new_message(**{k: {}})),
    'get_carrot_man': lambda sm: None,
    'driver_monitoring_hud_alert': lambda sm: 0,
    'signal_stop_object_requested': lambda *a, **kw: False,
  }
  exec(compile(ast.Module(body=[publish], type_ignores=[]), str(path), 'exec'), ns)

  cs_msg = car.CarState.new_message(canValid=True, gearShifter='drive')
  co_msg = car.CarOutput.new_message()
  co_msg.actuatorsOutput.torque = 0.2

  class SM:
    frame = 10
    recv_frame = {'longitudinalPlan': 10, 'radarState': 10}
    logMonoTime = {'longitudinalPlan': 0, 'modelV2': 0}
    valid = {'driverAssistance': False}
    data = {
      'carState': cs_msg,
      'carOutput': co_msg,
      'selfdriveState': log.SelfdriveState.new_message(active=False, enabled=False),
      'longitudinalPlan': log.LongitudinalPlan.new_message(),
      'carrotMan': NS(activeCarrot=0, xDistToTurn=0, vTurnSpeed=0, atcType='', xTurnInfo=0, nRoadLimitSpeed=0, szSdiDescr='', desiredSource='', desiredSpeed=0),
      'radarState': log.RadarState.new_message(),
      'modelV2': log.ModelDataV2.new_message(),
      'driverMonitoringState': log.DriverMonitoringState.new_message(),
    }

    def all_checks(self, _s):
      return True

    def __getitem__(self, k):
      return self.data[k]

  def make_ctrl(stock10_lat):
    return NS(
      sm=SM(),
      pm=NS(send=lambda k, v: sent.__setitem__(k, v)),
      CP=make_elantra_cp(),
      params=FakeParams({'SpeedFromPCM': 0}),
      is_vw_meb=False,
      stock10_lat=stock10_lat,
      curvature=0.0,
      desired_curvature=0.0,
      calibrated_pose=None,
      lanefull_mode_enabled=False,
      steer_limited_by_safety=False,
      LoC=NS(long_control_state=0, pid=NS(p=0.0, i=0.0, f=0.0)),
      px_steering=NS(active=False),
      physical_blinker_hold=NS(read=lambda _v: 0),
      lat_hud_state=lambda *_a: 0,
    )

  lac_log = log.ControlsState.LateralTorqueState.new_message()
  cc_on = car.CarControl.new_message(latActive=True)
  cc_on.actuators.torque = 0.5
  cc_off = car.CarControl.new_message(latActive=False)

  # OFF: AlwaysLateral 단독 활성/비활성 시 기존 동작과 동일하게 미변경
  ctrl_off = make_ctrl(False)
  ctrl_off.steer_limited_by_safety = False
  ns['publish'](ctrl_off, cc_on, lac_log)
  assert ctrl_off.steer_limited_by_safety is False
  ctrl_off.steer_limited_by_safety = True
  ns['publish'](ctrl_off, cc_off, lac_log)
  assert ctrl_off.steer_limited_by_safety is True

  # ON: AlwaysLateral 단독 활성 시 갱신, 비활성 시 False 클리어
  ctrl_on = make_ctrl(True)
  ns['publish'](ctrl_on, cc_on, lac_log)
  assert ctrl_on.steer_limited_by_safety is True
  ns['publish'](ctrl_on, cc_off, lac_log)
  assert ctrl_on.steer_limited_by_safety is False


def test_torqued_cache_guard_off_first_boot_and_change(monkeypatch):
  import openpilot.selfdrive.locationd.torqued as tq_mod
  cp = make_elantra_cp(lat_accel_factor=2.220, friction=0.1404)

  def make_cache_evt():
    ltp_evt = log.Event.new_message()
    ltp = ltp_evt.init('liveTorqueParameters')
    ltp.version = tq_mod.VERSION
    ltp.liveValid = True
    ltp.latAccelFactorFiltered = 2.072
    ltp.latAccelOffsetFiltered = -0.118
    ltp.frictionCoefficientFiltered = 0.106
    ltp.decay = 200.0
    ltp.points = []
    return ltp_evt.to_bytes()

  # (a) Stock10LateralEffective 미설정(None)/0/범위 밖/비정수/bool/get 예외: 캐시와 LiveTorqueSteerMax 모두 건드리지 않음
  for off_mode in (None, 0, -1, 4, 9, True, 1.0, "1", "1junk", "2.5", "bad"):
    init_off = {
      'CustomSteerMax': 280,
      'CarParamsPrevRoute': cp.as_builder().to_bytes(),
      'LiveTorqueParameters': make_cache_evt(),
    }
    if off_mode is not None:
      init_off[STOCK10_LATERAL_EFFECTIVE_PARAM] = off_mode
    fp_off = FakeParams(init_off)
    monkeypatch.setattr(tq_mod, 'Params', lambda fp=fp_off: fp)
    est_off = tq_mod.TorqueEstimator(cp)
    assert 'LiveTorqueParameters' in fp_off.store
    assert 'LiveTorqueSteerMax' not in fp_off.store
    assert est_off.filtered_params['latAccelFactor'].x == pytest.approx(2.072)

  class BrokenStock10Params(FakeParams):
    def get(self, key):
      if key == STOCK10_LATERAL_EFFECTIVE_PARAM:
        raise RuntimeError("read failed")
      return super().get(key)

  fp_err = BrokenStock10Params({
    'CustomSteerMax': 280,
    'CarParamsPrevRoute': cp.as_builder().to_bytes(),
    'LiveTorqueParameters': make_cache_evt(),
  })
  monkeypatch.setattr(tq_mod, 'Params', lambda: fp_err)
  est_err = tq_mod.TorqueEstimator(cp)
  assert 'LiveTorqueParameters' in fp_err.store
  assert 'LiveTorqueSteerMax' not in fp_err.store
  assert est_err.filtered_params['latAccelFactor'].x == pytest.approx(2.072)

  class NoGetIntStock10Params(FakeParams):
    def get_int(self, key):
      if key in ('Stock10Lateral', STOCK10_LATERAL_EFFECTIVE_PARAM):
        raise AssertionError("get_int must not be called for Stock10LateralEffective")
      return super().get_int(key)

  # (b) Stock10LateralEffective=1/2/3 첫 부팅(미기록 / -1): get_int 미호출 + 정상 캐시 보존 + 현재 값 280만 기록
  for valid_mode in (1, 2, 3):
    for saved in (None, -1):
      init = {
        STOCK10_LATERAL_EFFECTIVE_PARAM: valid_mode,
        'CustomSteerMax': 280,
        'CarParamsPrevRoute': cp.as_builder().to_bytes(),
        'LiveTorqueParameters': make_cache_evt(),
      }
      if saved is not None:
        init['LiveTorqueSteerMax'] = saved
      fp_first = NoGetIntStock10Params(init)
      monkeypatch.setattr(tq_mod, 'Params', lambda fp=fp_first: fp)
      est_first = tq_mod.TorqueEstimator(cp)
      assert 'LiveTorqueParameters' in fp_first.store
      assert fp_first.store['LiveTorqueSteerMax'] == 280
      assert est_first.filtered_params['latAccelFactor'].x == pytest.approx(2.072)

  # (c) Stock10LateralEffective=1/2/3 실제 스케일 변경(280 -> 255): get_int 미호출 + 캐시 삭제 + 255 기록
  for valid_mode in (1, 2, 3):
    fp_chg = NoGetIntStock10Params({
      STOCK10_LATERAL_EFFECTIVE_PARAM: valid_mode,
      'CustomSteerMax': 255,
      'LiveTorqueSteerMax': 280,
      'CarParamsPrevRoute': cp.as_builder().to_bytes(),
      'LiveTorqueParameters': make_cache_evt(),
    })
    monkeypatch.setattr(tq_mod, 'Params', lambda fp=fp_chg: fp)
    est_chg = tq_mod.TorqueEstimator(cp)
    assert 'LiveTorqueParameters' not in fp_chg.store
    assert fp_chg.store['LiveTorqueSteerMax'] == 255
    assert est_chg.filtered_params['latAccelFactor'].x == pytest.approx(2.220)

  # (d) ON(280) -> OFF(255 변경: 캐시 보존 + -2 마커 기록) -> ON(280 또는 255 복귀: 캐시 삭제)
  for reopen_steer_max in (280, 255):
    fp_cycle = NoGetIntStock10Params({
      STOCK10_LATERAL_EFFECTIVE_PARAM: 0,
      'CustomSteerMax': 255,
      'LiveTorqueSteerMax': 280,
      'CarParamsPrevRoute': cp.as_builder().to_bytes(),
      'LiveTorqueParameters': make_cache_evt(),
    })
    monkeypatch.setattr(tq_mod, 'Params', lambda fp=fp_cycle: fp)
    est_mid_off = tq_mod.TorqueEstimator(cp)
    assert 'LiveTorqueParameters' in fp_cycle.store
    assert fp_cycle.store['LiveTorqueSteerMax'] == -2
    assert est_mid_off.filtered_params['latAccelFactor'].x == pytest.approx(2.072)

    fp_cycle.store[STOCK10_LATERAL_EFFECTIVE_PARAM] = 3
    fp_cycle.store['CustomSteerMax'] = reopen_steer_max
    est_reopen = tq_mod.TorqueEstimator(cp)
    assert 'LiveTorqueParameters' not in fp_cycle.store
    assert fp_cycle.store['LiveTorqueSteerMax'] == reopen_steer_max
    assert est_reopen.filtered_params['latAccelFactor'].x == pytest.approx(2.220)

  # (e) OFF(-2 마커)로 시작한 뒤 주행 중 Stock10LateralEffective=3 전환 -> 1회성 캐시 삭제 및 오프라인 기본값 복구
  fp_live = NoGetIntStock10Params({
    STOCK10_LATERAL_EFFECTIVE_PARAM: 0,
    'CustomSteerMax': 255,
    'LiveTorqueSteerMax': -2,
    'CarParamsPrevRoute': cp.as_builder().to_bytes(),
    'LiveTorqueParameters': make_cache_evt(),
  })
  monkeypatch.setattr(tq_mod, 'Params', lambda: fp_live)
  est_live = tq_mod.TorqueEstimator(cp)
  assert est_live._stock10_cache_checked_on is False
  assert est_live.filtered_params['latAccelFactor'].x == pytest.approx(2.072)
  est_live.check_live_stock10_cache()
  assert est_live._stock10_cache_checked_on is False
  assert 'LiveTorqueParameters' in fp_live.store

  fp_live.store[STOCK10_LATERAL_EFFECTIVE_PARAM] = 3
  est_live.check_live_stock10_cache()
  assert est_live._stock10_cache_checked_on is True
  assert 'LiveTorqueParameters' not in fp_live.store
  assert fp_live.store['LiveTorqueSteerMax'] == 255
  assert est_live.filtered_params['latAccelFactor'].x == pytest.approx(2.220)
  assert est_live.filtered_params['latAccelOffset'].x == pytest.approx(0.0)
  assert est_live.filtered_params['frictionCoefficient'].x == pytest.approx(0.1404)

  # 재호출 시 1회성 보장 (캐시 재주입 후에도 다시 건드리지 않음)
  fp_live.store['LiveTorqueParameters'] = make_cache_evt()
  est_live.check_live_stock10_cache()
  assert 'LiveTorqueParameters' in fp_live.store


def test_control_io_tuning_wiring_for_stock10_lateral(monkeypatch):
  from openpilot.common.control_io import ControlIO, Tuning

  # 1) controlsd.Controls.run이 LaC_stock / LaC_stock10 모두에 Tuning을 주입하는지 확인
  controlsd_path = Path(__file__).parents[1] / 'controlsd.py'
  tree = ast.parse(controlsd_path.read_text(encoding='utf-8'))
  cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Controls')
  run_fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == 'run')
  sync_fn = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == '_sync_stock10_lateral_mode')

  class StopLoop(BaseException):
    pass

  class FakeIO:
    def __init__(self):
      self.background = self
      self.jobs = []
      self.started = False

    def every(self, cb, interval=0.):
      self.jobs.append((cb, interval))

    def start(self):
      self.started = True

  class FakeRatekeeper:
    def __init__(self, *_a, **_kw):
      pass

    def monitor_time(self):
      raise StopLoop

  fp = FakeParams({
    'Stock10Lateral': 2,
    'Stock10LateralSupported': True,
    'LateralTorqueCustom': 1,
    'LateralTorqueAccelFactor': 2250,
    'LateralTorqueFriction': 20,
  })
  import openpilot.selfdrive.controls.lib.latcontrol_torque_v1 as v1_mod
  monkeypatch.setattr(v1_mod, 'Params', lambda: fp)
  cp, ci = make_elantra_cp(lat_accel_factor=2.220, friction=0.1404), make_linear_ci()
  lac_stock = NS(params=fp, reset=lambda: None)
  lac_stock10 = v1_mod.LatControlTorqueV1(cp, ci)
  ctrl = NS(
    params=fp,
    physical_blinker_hold=NS(bind_cereal=lambda _io: None),
    carrot_controls=NS(params=None),
    LoC=NS(params=None),
    LaC_stock=lac_stock,
    LaC_stock10=lac_stock10,
    LaC=lac_stock10,
    stock10_lat_supported=True,
    stock10_lat_mode=2,
    stock10_lat=True,
    steer_limited_by_safety=False,
    update=lambda: None,
    state_control=lambda: (None, None),
    publish=lambda *_a: None,
  )

  import openpilot.common.control_io as control_io_mod
  monkeypatch.setattr(control_io_mod, 'ControlIO', FakeIO)
  ns = {
    'LatControlTorque': type('LatControlTorque', (), {}),
    'Ratekeeper': FakeRatekeeper,
    'STOCK10_LATERAL_EFFECTIVE_PARAM': STOCK10_LATERAL_EFFECTIVE_PARAM,
    'read_stock10_lateral_setting': read_stock10_lateral_setting,
  }
  exec(compile(ast.Module(body=[run_fn, sync_fn], type_ignores=[]), str(controlsd_path), 'exec'), ns)
  with pytest.raises(StopLoop):
    ns['run'](ctrl)

  assert isinstance(ctrl.params, Tuning)
  assert ctrl.LaC_stock.params is ctrl.params
  assert ctrl.LaC_stock10.params is ctrl.params

  # Tuning 스냅샷은 begin_frame() 전까지 기존 값을 유지하고, 비튜닝 키(get/put_int_nonblocking)는 원본에 위임
  fp.store['LateralTorqueAccelFactor'] = 2400
  fp.store['LateralTorqueFriction'] = 50
  ctrl.params.refresh()
  lac_stock10._refresh_custom_params(force=True)
  assert lac_stock10.torque_params.latAccelFactor == pytest.approx(2.250)
  assert lac_stock10.torque_params.friction == pytest.approx(0.020)

  ctrl.params.begin_frame()
  lac_stock10._refresh_custom_params(force=True)
  assert lac_stock10.torque_params.latAccelFactor == pytest.approx(2.400)
  assert lac_stock10.torque_params.friction == pytest.approx(0.050)

  fp.store['Stock10Lateral'] = 1
  ns['_sync_stock10_lateral_mode'](ctrl)
  assert ctrl.stock10_lat_mode == 1
  assert fp.store[STOCK10_LATERAL_EFFECTIVE_PARAM] == 1

  # 2) modeld.py mode 3 -> 1 전환이 frame % 100 != 0에서 일어나도 Tuning.begin_frame()으로 최신값 반영
  modeld_path = Path(__file__).parents[2] / 'modeld' / 'modeld.py'
  m_tree = ast.parse(modeld_path.read_text(encoding='utf-8'))
  poll = next(n for n in ast.walk(m_tree) if isinstance(n, ast.If) and ast.unparse(n.test) == 'not demo'
              and 'new_stock10_mode' in ast.unparse(n))
  m_fp = FakeParams({'SteerActuatorDelay': 10, 'LatSmoothSec': 5})
  now = [100.0]
  io = ControlIO(lambda: now[0])
  tuning = Tuning(io, m_fp, floats=('SteerActuatorDelay', 'LatSmoothSec'), interval=1.0)
  m_fp.store['SteerActuatorDelay'] = 30
  m_fp.store['LatSmoothSec'] = 18
  now[0] += 1.0
  io.service()
  # begin_frame() 전까지는 구 스냅샷(0.10, 0.05)이 남아 있어야 함
  assert tuning.get_float('SteerActuatorDelay') == pytest.approx(10.0)
  assert tuning.get_float('LatSmoothSec') == pytest.approx(5.0)

  env = dict(
    demo=False,
    stock10_lat_mode=3,
    stock10_lat_full=True,
    lat_delay_dynamic=0.43,
    get_effective_stock10_lateral_mode=lambda p: 1,
    sm={'liveDelay': NS(lateralDelay=0.43)},
    params=tuning,
  )
  exec(compile(ast.Module([poll], []), 'modeld.py', 'exec'), env)
  assert env['stock10_lat_full'] is False
  assert env['custom_lat_delay'] == pytest.approx(0.30)
  assert env['lat_smooth_seconds'] == pytest.approx(0.18)
  assert env['lat_delay_dynamic'] == pytest.approx(0.48)
