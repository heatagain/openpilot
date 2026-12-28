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

  def put_int(self, key, val):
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
  Stock10LatPID,
  VERSION,
  get_stock10_lateral_mode,
  is_stock10_lateral_enabled,
  is_stock10_lateral_supported,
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
  for invalid_mode in (-1, 0, 3, 9, True, 1.0, 2.5, "1", "1junk", "2.5", "bad", b"1"):
    assert get_stock10_lateral_mode(FakeParams({'Stock10Lateral': invalid_mode}), cp, ci_ok) == 0
    assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': invalid_mode}), cp, ci_ok) is False
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 0}), cp, ci_ok) is False
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 1}), cp, ci_ok) is True
  assert is_stock10_lateral_enabled(FakeParams({'Stock10Lateral': 2}), cp, ci_ok) is True
  assert is_stock10_lateral_enabled(None, cp, ci_ok) is False

  # Stock10Lateral은 get() INT 변환 경로만 사용하며 get_int()를 절대 호출하지 않음
  def _forbid_get_int(_key):
    raise AssertionError("get_int must not be called for Stock10Lateral")

  for valid_mode in (1, 2):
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
    'math': math, 'np': np, 'Number': Number, 'car': car, 'DT_CTRL': DT_CTRL, 'CV': CV,
    'MIN_LATERAL_CONTROL_SPEED': MIN_LATERAL_CONTROL_SPEED,
    'LaneChangeState': log.LaneChangeState, 'LaneChangeDirection': log.LaneChangeDirection,
    'ACTUATOR_FIELDS': tuple(car.CarControl.Actuators.schema.fields),
    'clip_curvature': clip_curvature, 'get_lag_adjusted_curvature': get_lag_adjusted_curvature,
    'laneless_curvature_smooth_tau': laneless_curvature_smooth_tau,
    'resolve_vehicle_model_steer_ratio': resolve_vehicle_model_steer_ratio,
    'lateral_vehicle_parameters': lateral_vehicle_parameters,
    'set_lane_change_blinkers': set_lane_change_blinkers,
    'inhibit_faulted_controls': inhibit_faulted_controls,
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
    LoC=NS(reset=lambda: None, update=lambda *a: (0.0, 0.0, 0.0), long_control_state=0),
    carrot_controls=NS(lat_suspend_control=lambda _cs, lat_active: lat_active),
    lateral_startup=NS(update=lambda *_a: True),
    lateral_started=True,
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


def test_laneless_smooth_tau_and_resolve_delay():
  # Default (stock10_lat=False, 모드 0/1) unchanged
  assert laneless_curvature_smooth_tau(10.0, 0.0, 0.0) == pytest.approx(0.10)
  assert laneless_curvature_smooth_tau(2.0, 0.0, 0.0) == pytest.approx(0.26)
  assert laneless_curvature_smooth_tau(2.0, 0.02, 0.0) == pytest.approx(0.10)

  # stock10_lat=True (모드 2): 30 km/h 이상 0.0, 11 km/h 이하 직진 0.26, 저속 급커브 0.10 유지
  assert laneless_curvature_smooth_tau(30.0 / 3.6, 0.0, 0.0, stock10_lat=True) == pytest.approx(0.0)
  assert laneless_curvature_smooth_tau(15.0, 0.0, 0.0, stock10_lat=True) == pytest.approx(0.0)
  assert laneless_curvature_smooth_tau(2.0, 0.0, 0.0, stock10_lat=True) == pytest.approx(0.26)
  assert laneless_curvature_smooth_tau(2.0, 0.02, 0.0, stock10_lat=True) == pytest.approx(0.10)
  mid = laneless_curvature_smooth_tau(20.0 / 3.6, 0.0, 0.0, stock10_lat=True)
  assert 0.0 < mid < 0.26

  # custom_delay > 0 우선, 0일 때 liveDelay, 둘 다 없으면 steerActuatorDelay + 0.2
  cp = make_elantra_cp(delay=0.1)
  ld_ok = NS(lateralDelay=0.4345, status='estimated')
  assert resolve_stock10_lat_delay(cp, ld_ok, True, 0.30) == pytest.approx(0.30)
  assert resolve_stock10_lat_delay(cp, ld_ok, True, 0.0) == pytest.approx(0.4345)
  ld_bad = NS(lateralDelay=0.4345, status='invalid')
  assert resolve_stock10_lat_delay(cp, ld_bad, True, 0.0) == pytest.approx(0.30)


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

  # (a) Stock10Lateral 미설정(None)/0/범위 밖/비정수/bool/get 예외: 캐시와 LiveTorqueSteerMax 모두 건드리지 않음
  for off_mode in (None, 0, -1, 3, 9, True, 1.0, "1", "1junk", "2.5", "bad"):
    init_off = {
      'CustomSteerMax': 280,
      'CarParamsPrevRoute': cp.as_builder().to_bytes(),
      'LiveTorqueParameters': make_cache_evt(),
    }
    if off_mode is not None:
      init_off['Stock10Lateral'] = off_mode
    fp_off = FakeParams(init_off)
    monkeypatch.setattr(tq_mod, 'Params', lambda fp=fp_off: fp)
    est_off = tq_mod.TorqueEstimator(cp)
    assert 'LiveTorqueParameters' in fp_off.store
    assert 'LiveTorqueSteerMax' not in fp_off.store
    assert est_off.filtered_params['latAccelFactor'].x == pytest.approx(2.072)

  class BrokenStock10Params(FakeParams):
    def get(self, key):
      if key == 'Stock10Lateral':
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
      if key == 'Stock10Lateral':
        raise AssertionError("get_int must not be called for Stock10Lateral")
      return super().get_int(key)

  # (b) Stock10Lateral=1/2 첫 부팅(미기록 / -1): get_int 미호출 + 정상 캐시 보존 + 현재 값 280만 기록
  for valid_mode in (1, 2):
    for saved in (None, -1):
      init = {
        'Stock10Lateral': valid_mode,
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

  # (c) Stock10Lateral=1/2 실제 스케일 변경(280 -> 255): get_int 미호출 + 캐시 삭제 + 255 기록
  for valid_mode in (1, 2):
    fp_chg = NoGetIntStock10Params({
      'Stock10Lateral': valid_mode,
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
