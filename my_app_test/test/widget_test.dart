import 'dart:io';
import 'dart:typed_data';

import 'package:flutter_test/flutter_test.dart';
import 'package:my_app_test/eval_logger.dart';

/// EvalLogger 의 명령 결과 판정 (OK / MISMATCH / TIMEOUT / WRITE_FAIL)과
/// 파일 기록·이어 쓰기 검증.
void main() {
  late Directory dir;
  late EvalLogger log;

  EvalLogger make() => EvalLogger(echoTimeout: const Duration(milliseconds: 150))
    ..appState = (() => 'STATE')
    ..initAt(dir);

  setUp(() {
    dir = Directory.systemTemp.createTempSync('eval_log_test');
    log = make();
  });

  tearDown(() {
    log.close();
    dir.deleteSync(recursive: true);
  });

  List<List<String>> cmdRows() => log.recent.where((r) => r[2] == 'CMD').toList();

  Uint8List echo(List<int> v) => Uint8List.fromList([0x01, ...v]);

  test('에코가 write 응답보다 먼저 와도 OK 한 줄', () async {
    final t = log.onWriteStart(3, [0x01, 0x03]);
    await Future.delayed(const Duration(milliseconds: 20));
    log.onStatus(echo([3, 0x01, 0x03]));
    expect(cmdRows(), isEmpty); // write 응답 대기
    log.onWriteDone(t, ok: true);
    final rows = cmdRows();
    expect(rows, hasLength(1));
    final r = rows.single;
    expect(r[4], 'WIND');
    expect(r[5], '0x01 0x03 (머리 3단)');
    expect(r[6], 'true');
    expect(r[11], 'OK');
    expect(int.parse(r[10]), greaterThanOrEqualTo(15));
    expect(log.stats.ok, 1);
    expect(log.stats.within1s, 1);
  });

  test('같은 char 여러 개 대기 중이면 값으로 짝을 찾는다', () {
    final a = log.onWriteStart(3, [1, 0]);
    final b = log.onWriteStart(3, [2, 1]);
    final c = log.onWriteStart(3, [3, 0]);
    for (final t in [a, b, c]) {
      log.onWriteDone(t, ok: true);
    }
    log.onStatus(echo([3, 2, 1]));
    log.onStatus(echo([3, 1, 0]));
    log.onStatus(echo([3, 3, 0]));
    expect(cmdRows().map((r) => '${r[3]}:${r[11]}'), ['2:OK', '1:OK', '3:OK']);
  });

  test('값이 다른 에코는 MISMATCH, 에코 없음은 TIMEOUT', () async {
    final a = log.onWriteStart(2, [0x02]);
    log.onWriteDone(a, ok: true);
    log.onStatus(echo([2, 0x03]));
    final b = log.onWriteStart(1, [0x01]);
    log.onWriteDone(b, ok: true);
    await Future.delayed(const Duration(milliseconds: 250));
    expect(cmdRows().map((r) => r[11]), ['MISMATCH', 'TIMEOUT']);
    expect(cmdRows()[0][9], '0x03');
    expect(log.stats.total, 2);
    expect(log.stats.ok, 0);
  });

  test('write 실패와 미연결은 WRITE_FAIL', () {
    final a = log.onWriteStart(1, [0x01]);
    log.onWriteDone(a, ok: false, error: 'GATT 133');
    log.onWriteSkipped(2, [0x00], '미연결');
    final rows = cmdRows();
    expect(rows.map((r) => r[11]), ['WRITE_FAIL', 'WRITE_FAIL']);
    expect(rows[0][14], 'GATT 133');
    expect(rows[1][6], 'false');
  });

  test('상태 수신·연결 이벤트 행', () {
    log.onStatus(Uint8List.fromList([0x02, 0x01]));
    log.onStatus(Uint8List.fromList([0x03, 0x03]));
    log.onEvent('connect', 'attempts=1 scan_rssi=-60');
    final other = log.recent.where((r) => r[2] != 'SESSION').toList();
    expect(other.map((r) => r[2]), ['STATUS', 'STATUS', 'CONN']);
    expect(other[0][5], contains('인식 1'));
    expect(other[1][5], contains('타겟-부위'));
  });

  test('다시 켜면 마지막 파일에 이어 쓰고 집계를 복원한다', () {
    final a = log.onWriteStart(1, [0x01]);
    log.onWriteDone(a, ok: true);
    log.onStatus(echo([1, 0x01]));
    final file = log.file!;

    log.close();
    final log2 = make();
    expect(log2.file!.uri.pathSegments.last, file.uri.pathSegments.last);
    expect(log2.stats.total, 1);
    final b = log2.onWriteStart(2, [0x02]);
    expect((log2.recent.isNotEmpty), isTrue);
    log2.onWriteDone(b, ok: true);
    log2.onStatus(echo([2, 0x02]));
    expect(log2.stats.total, 2);
    log2.close();

    final lines = file.readAsLinesSync();
    expect(lines.first.startsWith('﻿') || lines.first.startsWith('t_ms'), isTrue);
    final cmds = lines.skip(1).map(parseCsvLine).where((c) => c[2] == 'CMD').toList();
    expect(cmds.map((c) => c[3]), ['1', '2']); // 번호도 이어진다
    for (final c in lines.skip(1).map(parseCsvLine)) {
      expect(c, hasLength(kLogHeader.length));
    }
  });

  test('새 세션은 새 파일과 0부터 집계', () async {
    final a = log.onWriteStart(1, [0x01]);
    log.onWriteDone(a, ok: true);
    log.onStatus(echo([1, 0x01]));
    final first = log.file!.path;
    await Future.delayed(const Duration(milliseconds: 1100)); // 파일 이름이 초 단위
    log.newSession();
    expect(log.file!.path, isNot(first));
    expect(log.stats.total, 0);
    expect(log.logFiles(), hasLength(2));
  });

  test('CSV 따옴표 왕복', () {
    expect(parseCsvLine('a,"b,c","d ""e"""'), ['a', 'b,c', 'd "e"']);
  });
}
