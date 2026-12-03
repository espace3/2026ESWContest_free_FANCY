import 'dart:async';
import 'dart:typed_data';

import 'ble/ble_connection_service.dart';
import 'ble/ble_protocol.dart' as proto;
import 'fan_state_service.dart';

/// 데모 모드 — `flutter run --dart-define=DEMO=true` 로만 켜진다.
///
/// RPi·BLE가 없는 에뮬레이터에서 전체 화면 흐름과 일러스트를 시연하기 위한
/// 것으로, 일반 빌드에는 영향이 없다 (기본값 false — 상수라 트리 셰이킹됨).
const bool kDemoMode = bool.fromEnvironment('DEMO');

/// 가짜 연결 + RPi가 보낼 Status notify를 흉내낸다.
///
/// 주입은 실제 수신 경로([BleConnectionService.onStatusNotify] →
/// FanStateService 파싱)를 그대로 타므로, 화면은 실기와 똑같이 반응한다.
class DemoSimulator {
  DemoSimulator._();

  static Timer? _timer;

  static void start() {
    final ble = BleConnectionService.instance;
    final fan = FanStateService.instance;
    ble.startDemo();
    void send(List<int> v) => ble.onStatusNotify?.call(Uint8List.fromList(v));

    // 실기에선 모드 write 후 스냅샷 검증이 유효 모드를 갱신하지만 데모(가짜
    // 연결)는 검증을 건너뛴다 — 모드가 바뀌면 RPi처럼 유효 모드를 따라 보낸다.
    // (안 그러면 타겟(0x02) → 부위 모드 전환 시 낡은 0x02가 "이동 감지"로 보인다.)
    var lastMode = fan.modeByte;
    fan.addListener(() {
      if (fan.modeByte == lastMode) return;
      lastMode = fan.modeByte;
      scheduleMicrotask(() => send([proto.statusTypeEffectiveMode, lastMode]));
    });

    var step = 0;
    // 타겟 화면에 머무는 동안 3초 간격 시나리오:
    //   인식 → (부위 모드면) 이동 감지 → 복귀 → 대상 이탈 → 다시 인식 …
    _timer = Timer.periodic(const Duration(seconds: 3), (_) {
      if (!fan.powerOn || fan.page != 1) {
        step = 0;
        return;
      }
      switch (step++ % 8) {
        case 0:
          send([proto.statusTypeRecognition, 0x01]);
          send([proto.statusTypeEffectiveMode, fan.modeByte]);
        case 3:
          if (fan.bodyMode) send([proto.statusTypeEffectiveMode, 0x02]);
        case 5:
          send([proto.statusTypeEffectiveMode, fan.modeByte]);
        case 7:
          send([proto.statusTypeRecognition, 0x00]);
      }
    });
  }

  static void stop() {
    _timer?.cancel();
    _timer = null;
  }
}
