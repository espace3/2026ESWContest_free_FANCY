import 'dart:typed_data';

/// BLE 송수신 관찰자 — 평가용 앱(`my_app_test`)이 꽂아 명령·에코·연결 이벤트를
/// 기록하는 자리다. [BleConnectionService.tap]의 기본값은 null이라 제품 앱에서는
/// 아무 일도 하지 않는다.
///
/// 구현체는 관찰만 한다 — 예외를 던지거나 오래 막으면 안 된다 (BLE 경로 위에서
/// 동기로 불린다).
abstract class BleEventTap {
  /// write 직전 (연결돼 있고 실제로 보낼 때). 반환한 토큰이 [onWriteDone]으로 돌아온다.
  Object? onWriteStart(int charNo, List<int> value);

  /// write 결과 — 재발견 후 재시도까지 마친 최종 결과.
  /// [error]는 실패 원인(성공했지만 재시도를 거친 경우 첫 실패 원인).
  void onWriteDone(Object? token, {required bool ok, String? error});

  /// 연결이 없어 write를 보내지도 못했다.
  void onWriteSkipped(int charNo, List<int> value, String reason);

  /// Status notify 원본 — 에코백(0x01) 포함, 받은 순서대로.
  void onStatus(Uint8List value);

  /// 연결·끊김·재연결·스냅샷 read 등 그 밖의 이벤트.
  void onEvent(String type, String detail);
}
