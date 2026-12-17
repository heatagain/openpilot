"""오픈파일럿 1.0 순정 E2E 종방향 모드 공용 헬퍼."""

STOCK_E2E_LONGITUDINAL_PARAM = "StockE2ELongitudinal"
STOCK_E2E_PERSONALITY_MAX = 3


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
