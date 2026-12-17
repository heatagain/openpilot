"""오픈파일럿 1.0 순정 E2E 종방향 모드 공용 헬퍼."""

STOCK_E2E_LONGITUDINAL_PARAM = "StockE2ELongitudinal"
STOCK_E2E_PERSONALITY_MAX = 3
STOCK_ACCEL_MIN = -3.5
STOCK_ACCEL_MAX = 2.0


def has_stock_e2e_longitudinal_support(CP, has_longitudinal_control: bool = False) -> bool:
  """차량에서 Stock 1.0 E2E 종방향 모드를 지원할 수 있는지 판정한다.

  현대차 등에서는 AlphaLongitudinalEnabled=False여도 EnableRadarTracks 설정으로
  CP.openpilotLongitudinalControl=True가 될 수 있으므로 실제 CP 값을 우선 반영한다.
  """
  if CP is None:
    return True
  return bool(getattr(CP, "openpilotLongitudinalControl", False) or has_longitudinal_control)


def can_toggle_stock_e2e_longitudinal(ui_state) -> bool:
  """StockE2ELongitudinal 토글 전환(온로드 프로세스 재시작 포함)이 안전한지 판정한다.

  - 오프로드에서는 차량이 openpilot 종방향을 지원(또는 CP 미초기화)하면 허용.
  - 온로드에서는 AlwaysLateral 상시 조향 중 프로세스 재시작으로 조향이 끊기지 않도록
    정차 + 롱컨/조향 모두 비활성 + 소프트홀드 미작동 + 핵심 메시지 정상 수신일 때만 허용.
  """
  if ui_state is None:
    return False
  cp = getattr(ui_state, "CP", None)
  has_long = getattr(ui_state, "has_longitudinal_control", False)
  if cp is not None and not has_stock_e2e_longitudinal_support(cp, has_long):
    return False
  if not getattr(ui_state, "started", False):
    return True
  if getattr(ui_state, "engaged", False):
    return False

  sm = getattr(ui_state, "sm", None)
  if sm is None:
    return False
  required = ("carState", "carControl", "selfdriveState")
  alive = getattr(sm, "alive", None)
  valid = getattr(sm, "valid", None)
  try:
    if alive is not None and not all(bool(alive[k]) for k in required):
      return False
    if valid is not None and not all(bool(valid[k]) for k in required):
      return False
    ss = sm["selfdriveState"]
    cc = sm["carControl"]
    cs = sm["carState"]
  except Exception:
    return False

  if bool(getattr(ss, "enabled", False)):
    return False
  if bool(getattr(cc, "latActive", False)) or bool(getattr(cc, "longActive", False)):
    return False
  if not bool(getattr(cs, "standstill", False)) or float(getattr(cs, "vEgo", 1.0)) >= 0.1:
    return False
  if int(getattr(cs, "softHoldActive", 0)) > 0:
    return False
  return True


def is_stock_e2e_longitudinal(params, CP=None) -> bool:
  """StockE2ELongitudinal 토글 상태를 안전하게 조회한다.

  - openpilotLongitudinalControl을 사용하지 않는 차량에서는 항상 False.
  - 기존 데스크탑 단위 테스트의 모의 Params(키 미정의/get_bool 미구현)에서는 False로 폴백해
    기존 당근 회귀 테스트와 호환성을 유지한다.
  """
  if CP is not None and not getattr(CP, "openpilotLongitudinalControl", False):
    return False
  if params is None or not hasattr(params, "get_bool"):
    return False
  try:
    return bool(params.get_bool(STOCK_E2E_LONGITUDINAL_PARAM))
  except Exception:
    return False


def normalize_stock_e2e_personality_int(personality) -> int:
  """순정 1.0 3단계(0: aggressive, 1: standard, 2: relaxed) 범위로 정규화한다."""
  raw = getattr(personality, "raw", personality)
  try:
    idx = int(raw)
  except (TypeError, ValueError):
    name = str(personality)
    mapping = {
      "aggressive": 0,
      "standard": 1,
      "relaxed": 2,
      "moreRelaxed": 2,
    }
    idx = mapping.get(name, 1)
  if idx <= 0:
    return 0
  if idx == 1:
    return 1
  return 2


def normalize_stock_e2e_personality(personality):
  """LongitudinalPersonality enum을 순정 1.0 3단계 enum으로 정규화한다."""
  from openpilot.cereal import log
  idx = normalize_stock_e2e_personality_int(personality)
  if idx == 0:
    return log.LongitudinalPersonality.aggressive
  if idx == 1:
    return log.LongitudinalPersonality.standard
  return log.LongitudinalPersonality.relaxed
