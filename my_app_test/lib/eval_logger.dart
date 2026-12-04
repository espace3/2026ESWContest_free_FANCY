import 'dart:async';
import 'dart:io';
import 'dart:math' as math;

import 'package:flutter/foundation.dart';
import 'package:my_app/services/ble/ble_connection_service.dart';
import 'package:my_app/services/ble/ble_protocol.dart' as proto;
import 'package:my_app/services/fan_state_service.dart';
import 'package:path_provider/path_provider.dart';
import 'package:universal_ble/universal_ble.dart';

/// 앱 로그 CSV 열 — 'FANCY 최종 평가 실측 기록.xlsx' 로그 항목 표의 앱 항목.
///
///   type   CMD(명령 1건) / STATUS(0x02·0x03·0x04 수신) / CONN(연결 이벤트) / SESSION
///   CMD 행은 결과가 정해질 때(에코 수신 또는 3초 타임아웃) 한 줄로 쓴다.
const List<String> kLogHeader = [
  't_ms', // 이 행의 기준 시각 (CMD = 보낸 시각, 그 외 = 받은/일어난 시각), epoch ms
  'time', // t_ms 를 사람이 읽는 시각으로
  'type',
  'seq', // 앱에서 1씩 증가하는 명령 번호
  'char', // POWER / MODE / WIND
  'value', // 원래 바이트(hex)와 해석값 — 예: 0x01 0x03 (머리 3단)
  'write_ok', // BLE write 성공 여부 (true / false / pending)
  't_send_ms',
  't_echo_ms',
  'echo_value',
  'latency_ms', // t_echo − t_send
  'result', // OK / TIMEOUT / MISMATCH / WRITE_FAIL
  'app_state_before', // write 직전 앱 상태
  'app_state_after', // 결과가 정해진 시점의 앱 상태
  'detail', // write 에러 코드, 이벤트 내용 등
];

/// 명령 결과 집계 — 실측 기록 ⑦ (순서 13).
class CmdStats {
  int total = 0;
  int ok = 0;
  int within1s = 0;
  int timeout = 0;
  int mismatch = 0;
  int writeFail = 0;
  final List<int> latencies = []; // OK 명령의 응답 시간 (ms)

  int? get maxLatency => latencies.isEmpty ? null : latencies.reduce(math.max);

  int? percentile(double q) {
    if (latencies.isEmpty) return null;
    final s = [...latencies]..sort();
    return s[math.min(s.length - 1, (s.length * q).floor())];
  }

  void add(String result, int? latency) {
    total++;
    switch (result) {
      case 'OK':
        ok++;
        if (latency != null) {
          latencies.add(latency);
          if (latency <= 1000) within1s++;
        }
      case 'TIMEOUT':
        timeout++;
      case 'MISMATCH':
        mismatch++;
      case 'WRITE_FAIL':
        writeFail++;
    }
  }

  void clear() {
    total = ok = within1s = timeout = mismatch = writeFail = 0;
    latencies.clear();
  }
}

/// 보낸 명령 하나 — 에코·write 결과·타임아웃 중 무엇이 먼저 와도 한 줄로 모은다.
class _Cmd {
  _Cmd(this.seq, this.charNo, this.value, this.tSend, this.stateBefore);

  final int seq;
  final int charNo;
  final List<int> value;
  final int tSend;
  final String stateBefore;
  Timer? timer;

  bool writeDone = false;
  bool? writeOk;
  String? writeErr;

  int? tEcho;
  String? echoHex;
  String? result;
  bool emitted = false;
  bool droppedWhilePending = false;
}

/// 평가용 앱 로거 — [BleConnectionService.tap]에 꽂혀 명령·에코·연결을 기록한다.
///
/// 저장: 앱 문서 폴더의 `fancy_eval_logs/app_log_<시각>.csv`에 한 줄씩 덧붙이고
/// 줄마다 flush 한다 (앱이 죽어도 쓴 줄은 남는다). 앱을 다시 켜면 마지막 파일에
/// 이어 쓴다 — 새 파일은 로그 화면의 '새 세션'으로만 만든다.
///
/// 에코 매칭: RPi는 받은 바이트를 그대로 돌려준다 ([0x01, char#, 원본...]).
///   같은 char·같은 값인 가장 오래된 대기 명령 → OK
///   값이 다르면 같은 char의 가장 오래된 대기 명령 → MISMATCH
///   3초 안에 없으면 TIMEOUT (BleConnectionService.echoTimeout 과 같은 기준)
/// 제품 앱의 에코 처리(스냅샷 검증 등)와는 독립이다 — 관찰만 한다.
class EvalLogger extends ChangeNotifier implements BleEventTap {
  EvalLogger({this.echoTimeout = BleConnectionService.echoTimeout});

  static final instance = EvalLogger();

  final Duration echoTimeout;

  late Directory _dir;
  File? _file;
  RandomAccessFile? _raf;
  int _seq = 0;
  final _pending = <_Cmd>[];

  /// 화면 표시용 최근 행 (최신이 뒤). 파일에는 전부 남는다.
  final List<List<String>> recent = [];
  static const _recentMax = 400;

  /// 현재 세션 파일의 명령 집계.
  final stats = CmdStats();

  /// 마지막 CMD 결과 (화면 표시 색 등).
  String? lastResult;

  /// 상태 문자열 공급자 — 테스트에서 바꿔 끼운다.
  String Function() appState = describeAppState;

  File? get file => _file;
  Directory get dir => _dir;

  // ── 파일 ──────────────────────────────────────────────────────────────────

  Future<void> init() async {
    final base = await getApplicationDocumentsDirectory();
    initAt(Directory('${base.path}/fancy_eval_logs'));
  }

  /// [dir]의 마지막 로그 파일에 이어 쓰거나, 없으면 새 세션을 연다.
  void initAt(Directory dir) {
    _dir = dir..createSync(recursive: true);
    final files = logFiles();
    if (files.isEmpty) {
      newSession();
    } else {
      _openForAppend(files.last);
    }
    _writeRow(_row('SESSION', detail: 'app_start ${_file!.uri.pathSegments.last}'));
  }

  List<File> logFiles() {
    final list = _dir
        .listSync()
        .whereType<File>()
        .where((f) => f.path.endsWith('.csv'))
        .toList()
      ..sort((a, b) => a.path.compareTo(b.path));
    return list;
  }

  /// 새 로그 파일로 넘어간다 (집계·번호 초기화). 대기 중인 명령은 새 파일에 기록된다.
  void newSession() {
    _raf?.closeSync();
    final f = File('${_dir.path}/app_log_${_stamp(DateTime.now())}.csv');
    _raf = f.openSync(mode: FileMode.write);
    // BOM — 엑셀에서 바로 열어도 한글이 깨지지 않게.
    _raf!.writeFromSync(const [0xEF, 0xBB, 0xBF]);
    _raf!.writeStringSync('${_csvLine(kLogHeader)}\n');
    _raf!.flushSync();
    _file = f;
    _seq = 0;
    stats.clear();
    recent.clear();
    lastResult = null;
    notifyListeners();
  }

  /// 파일을 닫는다 (테스트 정리용 — 앱에서는 프로세스 종료까지 열어 둔다).
  void close() {
    for (final c in _pending) {
      c.timer?.cancel();
    }
    _raf?.closeSync();
    _raf = null;
  }

  void _openForAppend(File f) {
    _file = f;
    stats.clear();
    recent.clear();
    _seq = 0;
    // 이어 쓰기 전에 기존 행으로 집계·번호·화면 목록을 복원한다.
    final lines = f.readAsLinesSync();
    for (final line in lines.skip(1)) {
      final cols = parseCsvLine(line);
      if (cols.length != kLogHeader.length) continue;
      _remember(cols);
      if (cols[2] == 'CMD') {
        _seq = math.max(_seq, int.tryParse(cols[3]) ?? 0);
        stats.add(cols[11], int.tryParse(cols[10]));
        lastResult = cols[11];
      }
    }
    _raf = f.openSync(mode: FileMode.append);
    notifyListeners();
  }

  void _writeRow(List<String> cols) {
    final raf = _raf;
    if (raf == null) return;
    try {
      raf.writeStringSync('${_csvLine(cols)}\n');
      raf.flushSync();
    } catch (e) {
      debugPrint('평가 로그 쓰기 실패: $e');
    }
    _remember(cols);
    notifyListeners();
  }

  void _remember(List<String> cols) {
    recent.add(cols);
    if (recent.length > _recentMax) recent.removeRange(0, recent.length - _recentMax);
  }

  List<String> _row(
    String type, {
    int? t,
    String seq = '',
    String char = '',
    String value = '',
    String writeOk = '',
    String tSend = '',
    String tEcho = '',
    String echo = '',
    String latency = '',
    String result = '',
    String before = '',
    String after = '',
    String detail = '',
  }) {
    final ms = t ?? DateTime.now().millisecondsSinceEpoch;
    return [
      '$ms', _clock(ms), type, seq, char, value, writeOk, tSend, tEcho, echo,
      latency, result, before, after, detail,
    ];
  }

  // ── BleEventTap ───────────────────────────────────────────────────────────

  @override
  Object? onWriteStart(int charNo, List<int> value) {
    final cmd = _Cmd(++_seq, charNo, List.of(value),
        DateTime.now().millisecondsSinceEpoch, _safeState());
    cmd.timer = Timer(echoTimeout, () => _onTimeout(cmd));
    _pending.add(cmd);
    return cmd;
  }

  @override
  void onWriteDone(Object? token, {required bool ok, String? error}) {
    if (token is! _Cmd) return;
    token
      ..writeDone = true
      ..writeOk = ok
      ..writeErr = error;
    if (!ok) token.result ??= 'WRITE_FAIL';
    _tryEmit(token);
  }

  @override
  void onWriteSkipped(int charNo, List<int> value, String reason) {
    final now = DateTime.now().millisecondsSinceEpoch;
    final cmd = _Cmd(++_seq, charNo, List.of(value), now, _safeState())
      ..writeDone = true
      ..writeOk = false
      ..writeErr = reason
      ..result = 'WRITE_FAIL';
    _emit(cmd);
  }

  @override
  void onStatus(Uint8List value) {
    if (value.isEmpty) return;
    if (value[0] == proto.statusTypeEcho) {
      _onEcho(value);
      return;
    }
    _writeRow(_row('STATUS', value: describeStatus(value), after: _safeState()));
  }

  @override
  void onEvent(String type, String detail) {
    if (type == 'drop' || type == 'disconnect') {
      for (final c in _pending) {
        c.droppedWhilePending = true;
      }
    }
    _writeRow(_row('CONN', char: type, detail: detail, after: _safeState()));
  }

  // ── 에코 매칭 / 결과 확정 ─────────────────────────────────────────────────

  void _onEcho(Uint8List value) {
    final now = DateTime.now().millisecondsSinceEpoch;
    if (value.length < 2) return;
    final charNo = value[1];
    final original = value.sublist(2);
    final open = _pending.where((c) => c.result == null);
    _Cmd? cmd = open
        .where((c) => c.charNo == charNo && listEquals(c.value, original))
        .firstOrNull;
    var result = 'OK';
    if (cmd == null) {
      cmd = open.where((c) => c.charNo == charNo).firstOrNull;
      result = 'MISMATCH';
    }
    if (cmd == null) {
      _writeRow(_row('STATUS',
          t: now,
          value: describeStatus(value),
          detail: '짝 없는 에코 (이미 결과가 정해진 명령이거나 앱이 보내지 않은 값)'));
      return;
    }
    cmd
      ..tEcho = now
      ..echoHex = _hex(original)
      ..result = result;
    _tryEmit(cmd);
  }

  void _onTimeout(_Cmd cmd) {
    if (cmd.emitted) return;
    cmd.result ??= 'TIMEOUT';
    final wasTimeout = cmd.result == 'TIMEOUT';
    _emit(cmd); // write 결과를 못 받았어도 3초면 확정한다 (write_ok = pending)
    if (wasTimeout) unawaited(_logRssi('TIMEOUT seq=${cmd.seq}'));
  }

  /// 에코가 write 응답보다 먼저 오는 게 보통이다 — 둘 다 모이면 쓴다.
  void _tryEmit(_Cmd cmd) {
    if (cmd.emitted || cmd.result == null) return;
    if (!cmd.writeDone) return; // write 응답 대기 (늦으면 타임아웃이 확정)
    _emit(cmd);
  }

  void _emit(_Cmd cmd) {
    cmd.emitted = true;
    cmd.timer?.cancel();
    _pending.remove(cmd);
    final latency = cmd.tEcho == null ? null : cmd.tEcho! - cmd.tSend;
    final details = <String>[
      if (cmd.writeErr != null) cmd.writeErr!,
      if (cmd.result == 'TIMEOUT' && cmd.droppedWhilePending) '대기 중 연결 끊김',
    ];
    _writeRow(_row(
      'CMD',
      t: cmd.tSend,
      seq: '${cmd.seq}',
      char: charName(cmd.charNo),
      value: describeValue(cmd.charNo, cmd.value),
      writeOk: cmd.writeDone ? '${cmd.writeOk}' : 'pending',
      tSend: '${cmd.tSend}',
      tEcho: cmd.tEcho == null ? '' : '${cmd.tEcho}',
      echo: cmd.echoHex ?? '',
      latency: latency == null ? '' : '$latency',
      result: cmd.result!,
      before: cmd.stateBefore,
      after: _safeState(),
      detail: details.join(' / '),
    ));
    stats.add(cmd.result!, latency);
    lastResult = cmd.result;
    notifyListeners();
  }

  /// TIMEOUT 원인 설명용 RSSI — 연결돼 있을 때만, 실패는 무시.
  Future<void> _logRssi(String why) async {
    final ble = BleConnectionService.instance;
    final id = ble.deviceId;
    if (id == null || ble.isDebugFake) {
      _writeRow(_row('CONN', char: 'rssi', detail: '$why — 연결 없음'));
      return;
    }
    try {
      final rssi = await UniversalBle.readRssi(id).timeout(const Duration(seconds: 2));
      _writeRow(_row('CONN', char: 'rssi', detail: '$why rssi=$rssi dBm'));
    } catch (e) {
      _writeRow(_row('CONN', char: 'rssi', detail: '$why rssi 읽기 실패: $e'));
    }
  }

  String _safeState() {
    try {
      return appState();
    } catch (_) {
      return '?';
    }
  }

  /// ⑦에 옮겨 적을 요약 문장.
  String summaryText() {
    final s = stats;
    String pct(int n) => s.total == 0 ? '-' : '${(n * 100 / s.total).toStringAsFixed(1)}%';
    return [
      '전체 명령 수: ${s.total}회',
      '에코백을 받은 명령 수(OK): ${s.ok}회 (${pct(s.ok)})',
      '1 s 안에 에코백을 받은 수: ${s.within1s}회 (${pct(s.within1s)})',
      '최대 응답 시간: ${s.maxLatency ?? '-'} ms',
      '응답 시간 p50/p95: ${s.percentile(0.5) ?? '-'} / ${s.percentile(0.95) ?? '-'} ms',
      'TIMEOUT ${s.timeout} · MISMATCH ${s.mismatch} · WRITE_FAIL ${s.writeFail}',
    ].join('\n');
  }
}

// ── 표기 도우미 ─────────────────────────────────────────────────────────────

const _modeNames = {0x00: '기본-고정', 0x01: '기본-회전', 0x02: '타겟', 0x03: '타겟-부위'};
const _windTargets = {0x00: '공용', 0x01: '머리', 0x02: '상체', 0x03: '하체'};

String charName(int charNo) => switch (charNo) {
      proto.charNoPower => 'POWER',
      proto.charNoMode => 'MODE',
      proto.charNoWind => 'WIND',
      _ => 'CHAR$charNo',
    };

String _hex(List<int> v) =>
    v.map((b) => '0x${b.toRadixString(16).padLeft(2, '0').toUpperCase()}').join(' ');

String _level(int lv) => lv == 0 ? '정지' : '$lv단';

/// "0x01 0x03 (머리 3단)" 처럼 원래 바이트와 해석을 함께.
String describeValue(int charNo, List<int> v) {
  String meaning;
  if (charNo == proto.charNoPower && v.length == 1) {
    meaning = v[0] == 1 ? 'ON' : 'OFF';
  } else if (charNo == proto.charNoMode && v.length == 1) {
    meaning = _modeNames[v[0]] ?? '?';
  } else if (charNo == proto.charNoWind && v.length == 2) {
    meaning = '${_windTargets[v[0]] ?? '?'} ${_level(v[1])}';
  } else {
    meaning = '?';
  }
  return '${_hex(v)} ($meaning)';
}

String describeStatus(List<int> v) {
  final body = _hex(v);
  switch (v[0]) {
    case proto.statusTypeRecognition when v.length >= 2:
      return '$body (인식 ${v[1] != 0 ? '1 인식 중' : '0 미인식'})';
    case proto.statusTypeEffectiveMode when v.length >= 2:
      return '$body (유효 모드 ${_modeNames[v[1]] ?? '?'})';
    case proto.statusTypeSnapshot:
      return '$body (스냅샷)';
    case proto.statusTypeEcho:
      return '$body (에코)';
  }
  return body;
}

/// 앱 상태 — 전원, 모드, 공용·부위별 풍속. 예: "ON 타겟 공용3 부위0/1/0"
String describeAppState() {
  final f = FanStateService.instance;
  final body = '부위${f.bodyStrength(1)}/${f.bodyStrength(2)}/${f.bodyStrength(3)}';
  if (!f.powerOn) return 'OFF $body';
  final common = f.page == 0 ? f.basicStrength : f.targetStrength;
  return 'ON ${_modeNames[f.modeByte]} 공용$common $body';
}

String _two(int n) => n.toString().padLeft(2, '0');

String _stamp(DateTime d) =>
    '${d.year}${_two(d.month)}${_two(d.day)}_${_two(d.hour)}${_two(d.minute)}${_two(d.second)}';

String _clock(int ms) {
  final d = DateTime.fromMillisecondsSinceEpoch(ms);
  return '${_two(d.hour)}:${_two(d.minute)}:${_two(d.second)}.'
      '${d.millisecond.toString().padLeft(3, '0')}';
}

// ── CSV ─────────────────────────────────────────────────────────────────────

String _csvLine(List<String> cols) => cols.map((c) {
      final s = c.replaceAll(RegExp(r'[\r\n]+'), ' ');
      return s.contains(RegExp('[",]')) ? '"${s.replaceAll('"', '""')}"' : s;
    }).join(',');

/// [_csvLine]이 쓴 한 줄을 다시 칸으로 나눈다 (따옴표·이스케이프 처리).
List<String> parseCsvLine(String line) {
  if (line.startsWith('﻿')) line = line.substring(1);
  final out = <String>[];
  final sb = StringBuffer();
  var quoted = false;
  for (var i = 0; i < line.length; i++) {
    final ch = line[i];
    if (quoted) {
      if (ch == '"') {
        if (i + 1 < line.length && line[i + 1] == '"') {
          sb.write('"');
          i++;
        } else {
          quoted = false;
        }
      } else {
        sb.write(ch);
      }
    } else if (ch == '"') {
      quoted = true;
    } else if (ch == ',') {
      out.add(sb.toString());
      sb.clear();
    } else {
      sb.write(ch);
    }
  }
  out.add(sb.toString());
  return out;
}
