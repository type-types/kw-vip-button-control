"""엘리베이터 과제에서 지원하는 한국어 명령을 로컬에서 해석합니다."""

import re
import unicodedata
from collections.abc import Collection


NUMBER_WORDS = dict(zip("영일이삼사오육칠팔구", range(10)))
FLOORS = (3, 4, 5)
FLOOR = re.compile(r"(지하)?([0-9]{1,3}|[영일이삼사오육칠팔구])(?:층|번(?=버튼)|(?=버튼))")
# 전체 문장이 허용된 표현일 때만 실행합니다. '3층인지 확인해'도 구별합니다.
REQUEST = re.compile(
    r"(?:엘리베이터(?:에서|의)?)?목표(?:으로|로|을|의)?"
    r"(?:버튼(?:을|은)?)?(?:좀)?"
    r"(?:눌러|선택해|선택하여)(?:줘|주세요|주십시오|라)?"
    r"|(?:엘리베이터(?:에서|의)?)?목표(?:버튼)?(?:을|으로|로)?"
    r"(?:좀)?(?:누르세요|선택하세요|눌러주시겠어요|선택해주시겠어요)"
)
WAIT = re.compile(
    r"(?:잠깐|잠시|그대로)?(?:대기|정지|중지|멈춰|기다려)"
    r"(?:해|해줘|해주세요|하세요|줘|주세요)?"
)
PROHIBITION = re.compile(
    r"(?:엘리베이터(?:에서|의)?)?(?:목표(?:의|을|은)?)?(?:버튼(?:을|은)?)?"
    r"(?:누르지|선택하지|작동하지|움직이지)"
    r"(?:마|마세요|말아줘|말아주세요|말고(?:잠시)?(?:대기|정지|기다려)(?:해|해줘|해주세요|줘|주세요)?)"
)


def parse_command(text: str, available_floors: Collection[int] = FLOORS) -> dict:
    """허용한 동작과 장면에 존재하는 층을 확인해 action, floor, reason을 반환합니다."""
    text = unicodedata.normalize("NFKC", text)
    phrase = re.sub(r"\s+", "", text).rstrip(".!?")
    matches = list(FLOOR.finditer(phrase))
    floor = None
    if len(matches) == 1:
        basement, number = matches[0].groups()
        floor = int(number) if number.isascii() else NUMBER_WORDS[number]
        if basement:
            floor = -floor
    if len(matches) > 1:
        return {"action": "reject", "floor": None, "reason": "목표 층을 하나만 지정해 주세요."}
    template = FLOOR.sub("목표", phrase)
    if WAIT.fullmatch(phrase) or PROHIBITION.fullmatch(template):
        return {"action": "wait", "floor": floor, "reason": "대기 또는 금지 요청입니다."}
    if floor is None or not REQUEST.fullmatch(template):
        return {"action": "reject", "floor": floor, "reason": "지원하는 버튼 누르기 요청을 확인할 수 없습니다."}
    if floor not in available_floors:
        return {"action": "reject", "floor": floor, "reason": "장면에 해당 층 버튼이 없습니다."}
    return {"action": "press_button", "floor": floor, "reason": "장면에서 요청한 층 버튼을 찾았습니다."}
