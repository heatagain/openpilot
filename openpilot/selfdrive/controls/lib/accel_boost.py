"""오픈파일럿 1.0 순정 E2E 가속 보정(AccelBoost)."""
import numpy as np
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.stock_e2e import normalize_stock_e2e_personality

# 전방 10초 평균 계획 속도가 현재 속도 대비 얼마나 앞서 있는지에 따른 게이트 구간 (m/s)
PLAN_GATE = [-0.5, 1.0]


def get_accel_boost(personality=log.LongitudinalPersonality.standard):
  """주행 성향별 추가 가속 바이어스(m/s^2)와 가속 비율 배수를 반환한다."""
  p = normalize_stock_e2e_personality(personality)
  if p == log.LongitudinalPersonality.relaxed:
    return 0.0, 0.0
  elif p == log.LongitudinalPersonality.standard:
    return 0.15, 0.1
  elif p == log.LongitudinalPersonality.aggressive:
    return 0.3, 0.2
  else:
    raise NotImplementedError("Longitudinal personality not supported")


class AccelBoost:
  def __init__(self, dt=DT_MDL):
    # 짧은 1~3프레임 계획 흔들림 완화 필터
    self.plan_ahead_filter = FirstOrderFilter(0.0, 0.3, dt, initialized=False)
    # 감속 징후 시 즉시 0으로 떨어뜨리고, 개방 시 약 1초에 걸쳐 천천히 복귀하는 바이어스 필터
    self.bias_filter = FirstOrderFilter(0.0, 1.0, dt)

  def reset(self):
    self.plan_ahead_filter.initialized = False
    self.bias_filter.x = 0.0

  def update(self, sm, output_a_target_e2e, curve_offset):
    bias, gain = get_accel_boost(sm['selfdriveState'].personality)
    pos = sm['modelV2'].position
    # 향후 10초 평균 계획 속도(거리/시간)가 현재 속도보다 얼마나 앞서는지 계산
    if len(pos.x) and len(pos.t) and pos.t[-1] > 0.0:
      plan_ahead = pos.x[-1] / pos.t[-1] - max(sm['carState'].vEgo, 1.0)
    else:
      plan_ahead = PLAN_GATE[0]
    self.plan_ahead_filter.update(plan_ahead)
    # 전방이 열려 있고 코너 감속 오프셋이 0일 때만 부스트 게이트 활성화
    gate = float(np.interp(self.plan_ahead_filter.x, PLAN_GATE, [0.0, 1.0])) if curve_offset == 0.0 else 0.0
    self.bias_filter.x = min(self.bias_filter.x, bias * gate)
    self.bias_filter.update(bias * gate)

    # 제동은 모델에 맡기고 양의 가속 구간에서만 비율 부스트 적용
    gas_boost = gate * gain * max(output_a_target_e2e, 0.0)
    return float(output_a_target_e2e + gas_boost + self.bias_filter.x)
