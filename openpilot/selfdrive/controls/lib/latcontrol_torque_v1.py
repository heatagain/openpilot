"""openpilot 1.0 토크 조향 제어기 (LatControlTorque VERSION=1) 독립 모듈.

공용 PIDController(openpilot/common/pid.py)를 건드리지 않고 조향 전용 PID와
곡률 버퍼 기반 지연 정렬·저역필터 jerk 마찰 보상을 제공한다.
"""
from collections import deque
import math
import numpy as np

from openpilot.cereal import car, log
from openpilot.common.constants import ACCELERATION_DUE_TO_GRAVITY
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.controls.lib.drive_helpers import is_volkswagen_meb
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from opendbc.car.interfaces import CarInterfaceBase
from opendbc.car.lateral import apply_center_deadzone

STOCK10_LATERAL_PARAM = "Stock10Lateral"
STOCK10_LATERAL_EFFECTIVE_PARAM = "Stock10LateralEffective"
STOCK10_LATERAL_SUPPORTED_PARAM = "Stock10LateralSupported"
STOCK10_LATERAL_VALID_MODES = (1, 2, 3)

KP = 0.8
KI = 0.15

INTERP_SPEEDS = [1, 1.5, 2.0, 3.0, 5, 7.5, 10, 15, 30]
KP_INTERP = [250, 120, 65, 30, 11.5, 5.5, 3.5, 2.0, KP]

LP_FILTER_CUTOFF_HZ = 1.2
JERK_LOOKAHEAD_SECONDS = 0.19
JERK_GAIN = 0.3
LAT_ACCEL_REQUEST_BUFFER_SECONDS = 1.0
FRICTION_THRESHOLD = 0.2
VERSION = 1

MIN_LAT_DELAY_S = 0.05
MIN_LAT_ACCEL_FACTOR = 0.1


class Stock10LatPID:
  """openpilot v1.0 조향 전용 PID (공용 PIDController와 분리해 롱컨·팬 비회귀 보장)."""

  def __init__(self, k_p, k_i, k_d=0.0, pos_limit=1e308, neg_limit=-1e308, rate=100):
    self._k_p = ([0], [k_p]) if isinstance(k_p, (int, float)) else k_p
    self._k_i = ([0], [k_i]) if isinstance(k_i, (int, float)) else k_i
    self._k_d = ([0], [k_d]) if isinstance(k_d, (int, float)) else k_d

    self.set_limits(pos_limit, neg_limit)

    self.i_dt = 1.0 / rate
    self.speed = 0.0
    self.reset()

  @property
  def k_p(self):
    return np.interp(self.speed, self._k_p[0], self._k_p[1])

  @property
  def k_i(self):
    return np.interp(self.speed, self._k_i[0], self._k_i[1])

  @property
  def k_d(self):
    return np.interp(self.speed, self._k_d[0], self._k_d[1])

  def reset(self):
    self.p = 0.0
    self.i = 0.0
    self.d = 0.0
    self.f = 0.0
    self.control = 0.0

  def set_limits(self, pos_limit, neg_limit):
    self.pos_limit = pos_limit
    self.neg_limit = neg_limit

  def update(self, error, error_rate=0.0, speed=0.0, feedforward=0.0, freeze_integrator=False):
    self.speed = speed
    self.p = self.k_p * float(error)
    self.d = self.k_d * float(error_rate)
    self.f = float(feedforward)

    if not freeze_integrator:
      i = self.i + self.k_i * self.i_dt * float(error)

      # 출력 포화 시 적분 windup 방지 (v1.0 방식)
      test_control = self.p + i + self.d + self.f
      i_upperbound = self.i if test_control > self.pos_limit else self.pos_limit
      i_lowerbound = self.i if test_control < self.neg_limit else self.neg_limit
      self.i = float(np.clip(i, i_lowerbound, i_upperbound))

    control = self.p + self.i + self.d + self.f
    self.control = float(np.clip(control, self.neg_limit, self.pos_limit))
    return self.control


def is_stock10_lateral_car_supported(CP, CI) -> bool:
  """정적 차종 조건(선형 토크 제어, 각도/VW MEB 제외)만 판정한다(주행 중 가변 NNFF 설정 제외)."""
  if CP is None or CI is None:
    return False
  if CP.steerControlType == car.CarParams.SteerControlType.angle:
    return False
  if CP.lateralTuning.which() != 'torque':
    return False
  if is_volkswagen_meb(CP):
    return False
  cb = CI.torque_from_lateral_accel()
  func = getattr(cb, '__func__', getattr(cb, 'func', cb))
  return func is CarInterfaceBase.torque_from_lateral_accel_linear


def is_stock10_lateral_supported(CP, CI) -> bool:
  """선형 토크 제어 차종이면서 NNFF/각도/VW MEB가 아닌 경우에만 True를 반환한다."""
  if not is_stock10_lateral_car_supported(CP, CI):
    return False
  if bool(getattr(CI, 'use_nnff', False)) or bool(getattr(CI, 'use_nnff_lite', False)):
    return False
  return True


def _parse_strict_int_mode(raw, allowed) -> int | None:
  if isinstance(raw, int) and not isinstance(raw, bool) and raw in allowed:
    return int(raw)
  return None


def read_stock10_lateral_setting(params) -> int:
  """Stock10Lateral 사용자 설정만 엄격하게 정수(0/1/2/3)로 조회한다(get_int 미호출)."""
  if params is None or not hasattr(params, "get"):
    return 0
  try:
    raw = params.get(STOCK10_LATERAL_PARAM)
  except Exception:
    return 0
  mode = _parse_strict_int_mode(raw, STOCK10_LATERAL_VALID_MODES)
  return mode if mode is not None else 0


def is_stock10_lateral_drive_supported(params, CP, CI) -> bool:
  """정적 차종 조건과 주행 시작 시 고정된 NNFF 지원 여부(Stock10LateralSupported)를 함께 확인한다."""
  if not is_stock10_lateral_car_supported(CP, CI) or params is None or not hasattr(params, "get"):
    return False
  try:
    return params.get(STOCK10_LATERAL_SUPPORTED_PARAM) is True
  except Exception:
    return False


def get_stock10_lateral_mode(params, CP, CI) -> int:
  """시동 시 1회 Stock10Lateral 모드(0: 꺼짐, 1: 제어기만, 2: 0.03s 보간, 3: 1.0 방식)를 조회한다."""
  if not is_stock10_lateral_supported(CP, CI):
    return 0
  return read_stock10_lateral_setting(params)


def get_effective_stock10_lateral_mode(params, CP=None, CI=None) -> int:
  """주행 중 유효 모드(Stock10LateralEffective)만 엄격하게 조회한다(폴백 금지).

  주행 중 NNFF/NNFFLite 설정이 바뀌고 controlsd만 재시작하더라도 modeld·torqued와 모드가
  갈라지지 않도록, 정적 차종 조건(is_stock10_lateral_car_supported)만 재검사한다.
  """
  if (CP is not None or CI is not None) and not is_stock10_lateral_car_supported(CP, CI):
    return 0
  if params is None or not hasattr(params, "get"):
    return 0
  try:
    raw = params.get(STOCK10_LATERAL_EFFECTIVE_PARAM)
  except Exception:
    return 0
  mode = _parse_strict_int_mode(raw, STOCK10_LATERAL_VALID_MODES)
  return mode if mode is not None else 0


def latch_stock10_lateral_mode(params, CP, CI) -> int:
  """주행 시작 시 차종·NNFF 지원 여부를 고정하고 유효 모드를 modeld·controlsd·torqued에 공유한다."""
  car_ok = is_stock10_lateral_car_supported(CP, CI)
  if not car_ok:
    supported = False
  else:
    existing_sup = None
    if params is not None and hasattr(params, "get"):
      try:
        raw_sup = params.get(STOCK10_LATERAL_SUPPORTED_PARAM)
        if isinstance(raw_sup, bool):
          existing_sup = raw_sup
      except Exception:
        existing_sup = None
    # card 재시작 시 주행 중 NNFF 변경으로 지원 여부가 뒤바뀌지 않도록 기존 bool 값을 보존
    supported = bool(car_ok and existing_sup) if existing_sup is not None else is_stock10_lateral_supported(CP, CI)

  if params is not None and hasattr(params, "put_bool"):
    try:
      params.put_bool(STOCK10_LATERAL_SUPPORTED_PARAM, supported)
    except Exception:
      supported = False

  mode = read_stock10_lateral_setting(params) if supported else 0
  if params is not None and hasattr(params, "put_int"):
    try:
      params.put_int(STOCK10_LATERAL_EFFECTIVE_PARAM, mode)
    except Exception:
      return 0
  return mode


def is_stock10_lateral_enabled(params, CP, CI) -> bool:
  """시동 시 1회 토글 상태를 안전하게 조회한다."""
  return get_stock10_lateral_mode(params, CP, CI) > 0


def resolve_stock10_lat_delay(CP, live_delay_msg, live_delay_valid: bool, custom_delay_s: float) -> float:
  """v1.0 토크 버퍼용 조향 지연값 결정 로직.

  핸들각 기준 실제 지연은 lagd 학습값(차체 요반응)보다 짧으므로
  사용자 설정(SteerActuatorDelay > 0)을 우선 사용하고, 0일 때만 liveDelay를 사용한다.
  """
  ld_val = float(getattr(live_delay_msg, 'lateralDelay', 0.0)) if live_delay_msg is not None else 0.0
  ld_status = getattr(live_delay_msg, 'status', None) if live_delay_msg is not None else None
  if custom_delay_s is not None and math.isfinite(custom_delay_s) and custom_delay_s > 0.0:
    delay = float(custom_delay_s)
  elif live_delay_valid and math.isfinite(ld_val) and ld_val > 0.0 and str(ld_status) != 'invalid':
    delay = ld_val
  else:
    delay = float(CP.steerActuatorDelay) + 0.2
  return float(np.clip(delay, MIN_LAT_DELAY_S, LAT_ACCEL_REQUEST_BUFFER_SECONDS))


class LatControlTorqueV1(LatControl):
  """openpilot v1.0 LatControlTorque (곡률 버퍼 개선판)."""

  def __init__(self, CP, CI, dt: float = DT_CTRL, ignore_custom_params: bool = False):
    super().__init__(CP, CI)
    self.dt = float(dt)
    self.ignore_custom_params = bool(ignore_custom_params)
    self.default_lat_delay = float(CP.steerActuatorDelay) + 0.2
    self.torque_params = CP.lateralTuning.torque.as_builder()
    self.latAccelFactor_default = float(self.torque_params.latAccelFactor)
    self.latAccelOffset_default = float(self.torque_params.latAccelOffset)
    self.friction_default = float(self.torque_params.friction)
    self.steering_angle_deadzone_deg = float(self.torque_params.steeringAngleDeadzoneDeg)

    self.pid = Stock10LatPID([INTERP_SPEEDS, KP_INTERP], KI, rate=1.0 / self.dt)
    self.curvature_request_buffer_len = max(4, int(round(LAT_ACCEL_REQUEST_BUFFER_SECONDS / self.dt)))
    self.curvature_request_buffer = deque([0.0] * self.curvature_request_buffer_len,
                                          maxlen=self.curvature_request_buffer_len)
    self.lookahead_frames = int(round(JERK_LOOKAHEAD_SECONDS / self.dt))
    self.jerk_filter = FirstOrderFilter(0.0, 1.0 / (2.0 * np.pi * LP_FILTER_CUTOFF_HZ), self.dt)

    self.prev_active = False
    self.frame = 0
    self.lateralTorqueCustom = 0
    self._last_live_torque_params: tuple[float, float, float] | None = None
    try:
      self.params = Params()
    except Exception:
      self.params = None
    self._refresh_custom_params(force=True)
    self.update_limits()

  def update_limits(self):
    factor = max(float(self.torque_params.latAccelFactor), 1e-3)
    self.pid.set_limits(self.steer_max * factor, -self.steer_max * factor)

  def _refresh_custom_params(self, force: bool = False):
    if self.ignore_custom_params:
      if self.lateralTorqueCustom > 0 or force:
        self.torque_params.latAccelFactor = self.latAccelFactor_default
        self.torque_params.friction = self.friction_default
        self.torque_params.latAccelOffset = self.latAccelOffset_default
        self.update_limits()
      self.lateralTorqueCustom = 0
      return
    if self.params is None:
      return
    try:
      custom = int(self.params.get_int("LateralTorqueCustom"))
    except Exception:
      return

    if custom > 0:
      try:
        accel_factor = float(self.params.get_float("LateralTorqueAccelFactor")) * 0.001
        friction = float(self.params.get_float("LateralTorqueFriction")) * 0.001
      except Exception:
        return
      if math.isfinite(accel_factor) and accel_factor > MIN_LAT_ACCEL_FACTOR:
        self.torque_params.latAccelFactor = accel_factor
      if math.isfinite(friction) and friction >= 0.0:
        self.torque_params.friction = friction
      self.torque_params.latAccelOffset = self.latAccelOffset_default
      self.update_limits()
    elif self.lateralTorqueCustom > 0 or force:
      # 1 -> 0 전환 시 기본값으로 즉시 복구 (기존 > 1 버그 수정)
      self.torque_params.latAccelFactor = self.latAccelFactor_default
      self.torque_params.friction = self.friction_default
      self.torque_params.latAccelOffset = self.latAccelOffset_default
      self.update_limits()
    self.lateralTorqueCustom = custom

  def set_ignore_custom_params(self, ignore: bool):
    """모드 3 ↔ 모드 1/2 실시간 전환 시 토크 파라미터를 즉시 적용한다."""
    self.ignore_custom_params = bool(ignore)
    if self.ignore_custom_params:
      self.lateralTorqueCustom = 0
      if self._last_live_torque_params is not None:
        factor, offset, friction = self._last_live_torque_params
        self.torque_params.latAccelFactor = factor
        self.torque_params.latAccelOffset = offset
        self.torque_params.friction = friction
      else:
        self.torque_params.latAccelFactor = self.latAccelFactor_default
        self.torque_params.latAccelOffset = self.latAccelOffset_default
        self.torque_params.friction = self.friction_default
      self.update_limits()
    else:
      self._refresh_custom_params(force=True)
      if self.lateralTorqueCustom <= 0 and self._last_live_torque_params is not None:
        factor, offset, friction = self._last_live_torque_params
        self.torque_params.latAccelFactor = factor
        self.torque_params.latAccelOffset = offset
        self.torque_params.friction = friction
        self.update_limits()

  def update_live_torque_params(self, latAccelFactor, latAccelOffset, friction):
    if not (math.isfinite(latAccelFactor) and math.isfinite(latAccelOffset) and math.isfinite(friction)):
      return
    if latAccelFactor <= MIN_LAT_ACCEL_FACTOR:
      return
    self._last_live_torque_params = (float(latAccelFactor), float(latAccelOffset), float(max(0.0, friction)))
    if self.lateralTorqueCustom > 0 and not self.ignore_custom_params:
      return
    self.torque_params.latAccelFactor = self._last_live_torque_params[0]
    self.torque_params.latAccelOffset = self._last_live_torque_params[1]
    self.torque_params.friction = self._last_live_torque_params[2]
    self.update_limits()

  def reset(self):
    super().reset()
    self.pid.reset()
    self.jerk_filter.x = 0.0
    self.prev_active = False

  def update(self, active, CS, VM, params, steer_limited_by_controls, desired_curvature, CC, curvature_limited,
             model_data=None, lat_delay=None):
    self.frame += 1
    if self.frame % 10 == 0:
      self._refresh_custom_params()

    pid_log = log.ControlsState.LateralTorqueState.new_message()
    pid_log.version = VERSION

    # NaN/Inf 입력 가드: jerk 필터 오염 방지
    if not (math.isfinite(desired_curvature) and math.isfinite(CS.vEgo) and
            math.isfinite(CS.steeringAngleDeg) and math.isfinite(params.angleOffsetDeg) and
            math.isfinite(params.roll)):
      self.jerk_filter.x = 0.0
      self.pid.reset()
      self.prev_active = False
      pid_log.active = False
      safe_angle = float(CS.steeringAngleDeg) if math.isfinite(CS.steeringAngleDeg) else 0.0
      return 0.0, safe_angle, pid_log

    measured_curvature = -VM.calc_curvature(math.radians(CS.steeringAngleDeg - params.angleOffsetDeg), CS.vEgo, params.roll)
    if not math.isfinite(measured_curvature):
      self.jerk_filter.x = 0.0
      self.pid.reset()
      self.prev_active = False
      pid_log.active = False
      return 0.0, float(CS.steeringAngleDeg), pid_log

    v_sq = float(CS.vEgo) ** 2
    measurement = measured_curvature * v_sq

    # 상시조향(AlwaysLateral) 및 재활성 복귀 시 버퍼를 현재 곡률로 프리필해 첫 프레임 출력 점프 방지
    if active and not self.prev_active:
      self.curvature_request_buffer = deque([float(measured_curvature)] * self.curvature_request_buffer_len,
                                            maxlen=self.curvature_request_buffer_len)
      self.jerk_filter.x = 0.0
      self.pid.reset()
    self.prev_active = bool(active)

    # 곡률 자체를 버퍼에 저장해 감속/가속 코너링 시 속도 제곱 변화로 생기는 가짜 오차·jerk 차단
    buf_curv = float(desired_curvature) if active else float(measured_curvature)
    self.curvature_request_buffer.append(buf_curv)

    eff_delay = (float(lat_delay) if (lat_delay is not None and math.isfinite(lat_delay) and lat_delay > 0.0)
                 else self.default_lat_delay)
    delay_frames = int(np.clip(eff_delay / self.dt + 1, 1, self.curvature_request_buffer_len))

    expected_curvature = self.curvature_request_buffer[-delay_frames]
    setpoint = expected_curvature * v_sq
    future_desired_lateral_accel = float(desired_curvature) * v_sq
    error = setpoint - measurement

    lookahead_idx = int(np.clip(-delay_frames + self.lookahead_frames, -self.curvature_request_buffer_len + 1, -2))
    raw_curvature_rate = (self.curvature_request_buffer[lookahead_idx + 1] -
                          self.curvature_request_buffer[lookahead_idx - 1]) / (2.0 * self.dt)
    raw_lateral_jerk = raw_curvature_rate * v_sq
    desired_lateral_jerk = float(self.jerk_filter.update(raw_lateral_jerk))
    if not math.isfinite(desired_lateral_jerk):
      self.jerk_filter.x = 0.0
      desired_lateral_jerk = 0.0

    # 1.0 마찰 보상: 횡가속도 공간 단위(friction * latAccelFactor, FRICTION_THRESHOLD=0.2)
    roll_compensation = float(params.roll) * ACCELERATION_DUE_TO_GRAVITY
    curvature_deadzone = abs(VM.calc_curvature(math.radians(self.steering_angle_deadzone_deg), CS.vEgo, 0.0))
    lateral_accel_deadzone = curvature_deadzone * v_sq
    friction_input = apply_center_deadzone(error + JERK_GAIN * desired_lateral_jerk, lateral_accel_deadzone)
    friction_scale = float(self.torque_params.friction) * float(self.torque_params.latAccelFactor)
    friction_lataccel = float(np.interp(friction_input, [-FRICTION_THRESHOLD, FRICTION_THRESHOLD],
                                        [-friction_scale, friction_scale]))
    ff = future_desired_lateral_accel - roll_compensation - float(self.torque_params.latAccelOffset) + friction_lataccel

    if not active:
      output_torque = 0.0
      pid_log.active = False
      angle_steers_des = float(CS.steeringAngleDeg)
    else:
      angle_steers_des = math.degrees(VM.get_steer_from_curvature(-desired_curvature, CS.vEgo, params.roll)) + params.angleOffsetDeg
      pid_log.error = float(error)

      freeze_integrator = steer_limited_by_controls or CS.steeringPressed or CS.vEgo < 5
      output_lataccel = self.pid.update(pid_log.error, speed=CS.vEgo, feedforward=ff,
                                        freeze_integrator=freeze_integrator)
      factor = max(float(self.torque_params.latAccelFactor), 1e-3)
      output_torque = float(np.clip(output_lataccel / factor, -self.steer_max, self.steer_max))

      pid_log.active = True
      pid_log.p = float(self.pid.p)
      pid_log.i = float(self.pid.i)
      pid_log.d = float(self.pid.d)
      pid_log.f = float(self.pid.f)
      pid_log.output = float(-output_torque)
      pid_log.actualLateralAccel = float(measurement)
      pid_log.desiredLateralAccel = float(setpoint)
      pid_log.desiredLateralJerk = float(desired_lateral_jerk)
      pid_log.saturated = bool(self._check_saturation(self.steer_max - abs(output_torque) < 1e-3, CS,
                                                      steer_limited_by_controls, curvature_limited))

    # TODO left is positive in this convention
    return -output_torque, angle_steers_des, pid_log
