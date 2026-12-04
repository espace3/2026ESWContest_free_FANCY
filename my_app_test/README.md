# FANCY 평가용 앱 (my_app_test)

최종 평가('FANCY 최종 평가 실측 기록.xlsx')의 **앱 로그**를 남기는 테스트용 앱입니다.
화면·BLE·상태 로직은 제품 앱 `../my_app`의 코드를 그대로 씁니다(path 의존성).
이 앱이 더하는 것은 로그 기록과 로그 화면뿐입니다.

| | 제품 앱 | 평가용 앱 |
|---|---|---|
| applicationId | `com.esw.fan` | `com.esw.fan.evaltest` |
| 앱 이름 | 스마트 선풍기 리모컨 | FANCY 평가 |
| 표시 | – | 우상단 `TEST` 띠, 우하단 `LOG n` 버튼 |

applicationId가 달라서 **2.x 제품 앱과 같은 폰에 함께 설치되고, 서로 덮어쓰지 않습니다.**

## 빌드

```bash
cd app/my_app_test
flutter build apk --release
# → build/app/outputs/flutter-apk/app-release.apk
```

## 기록하는 것

명령마다 CSV 한 줄 (`type=CMD`). 에코를 받거나 3초가 지나 결과가 정해질 때 씁니다.

| 열 | 내용 |
|---|---|
| `seq` | 앱에서 1씩 증가하는 명령 번호 |
| `t_send_ms` | 보낸 시각 (스마트폰 시계, epoch ms — 라즈베리파이 `rpi_events.csv`와 맞출 때 사용) |
| `char`, `value` | POWER / MODE / WIND, 원래 바이트와 해석값 (예: `0x01 0x03 (머리 3단)`) |
| `write_ok` | BLE write 성공 여부. 실패 원인은 `detail` |
| `t_echo_ms`, `echo_value` | 에코백을 받은 시각과 값 |
| `latency_ms` | t_echo − t_send |
| `result` | OK / TIMEOUT(3초) / MISMATCH(같은 특성의 다른 값이 돌아옴) / WRITE_FAIL |
| `app_state_before/after` | 전원, 모드, 공용·부위별 풍속 (예: `ON 타겟 공용3 부위0/1/0`) |

그 밖의 행:
- `STATUS`: 0x02 사용자 인식, 0x03 유효 모드 알림을 받은 시각과 값
- `CONN`: 연결(시도 횟수·스캔 RSSI), 끊김, 자동 재연결, 스냅샷 read. TIMEOUT이 나면 그때 RSSI를 한 번 읽어 남김
- `SESSION`: 앱 시작

`write_ok`가 `pending`이면 3초 안에 write 응답도 오지 않은 것입니다.
`app_state_before`는 write 직전 값이라, 화면 값을 먼저 바꾸고 보내는 WIND 명령은 이미 새 값으로 찍힙니다.

## 저장과 내보내기

- 앱 내부 폴더 `fancy_eval_logs/app_log_<시각>.csv`에 줄마다 덧붙이고 바로 flush합니다. 앱을 다시 켜면 마지막 파일에 이어 씁니다.
- `LOG` 버튼 → 로그 화면
  - 상단 **⑦ 앱 응답** 요약: 전체 명령 수 / 에코백을 받은 수 / 1 s 안에 받은 수 / 최대 응답 시간. 실측 기록 ⑦에 그대로 옮기면 됩니다(복사 버튼).
  - 공유 버튼: 현재 세션 CSV 내보내기. ⋮ 메뉴: 모든 세션 내보내기, **새 세션 시작**(새 파일, 집계 0부터)
- 실험 당일에는 시작 전에 **새 세션 시작**을 눌러 두세요.

## 라즈베리파이 쪽

`body-mode-tracking/main_test.py` (엑셀의 `main_debug.py`)가 같은 시각 기준(epoch ms)으로 `rpi_events.csv`를 남깁니다.
양쪽 시계가 NTP로 맞아 있어야 두 로그를 시각으로 맞출 수 있습니다.
