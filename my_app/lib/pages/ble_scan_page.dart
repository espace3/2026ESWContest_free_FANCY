import 'dart:async';

import 'package:flutter/material.dart';
import 'package:universal_ble/universal_ble.dart';

import '../services/ble/ble_connection_service.dart';
import '../services/ble/ble_protocol.dart' as proto;

/// 선풍기 연결 페이지.
///
/// - 스캔 결과 중 **우리 선풍기(ESW-FAN — 서비스 UUID 또는 이름)만** 보여준다.
///   다른 BLE 기기는 연결할 수 없으므로 목록에 올리지 않는다.
/// - 연결된 기기는 광고를 멈춰 스캔에 안 잡히므로 상단 고정 카드로 보여주고,
///   거기서 해제한다.
/// - 실패 안내는 스낵바로만 — 진단용 로그는 debugPrint(개발 콘솔)로 남긴다.
/// - 연결 상태 자체는 [BleConnectionService](앱 전역 싱글턴)가 들고 있어서,
///   이 페이지를 나가도(뒤로가기) 연결이 끊기지 않는다.
class BleScanPage extends StatefulWidget {
  const BleScanPage({super.key});

  @override
  State<BleScanPage> createState() => _BleScanPageState();
}

class _BleScanPageState extends State<BleScanPage> {
  final _devices = <String, BleDevice>{}; // deviceId → 최신 스캔 결과
  final _ble = BleConnectionService.instance;

  StreamSubscription<BleDevice>? _scanSub;
  bool _scanning = false;
  bool _busy = false; // 연결 중 중복 조작 방지

  @override
  void initState() {
    super.initState();
    _ble.addListener(_onConnectionChanged);
  }

  @override
  void dispose() {
    _ble.removeListener(_onConnectionChanged);
    _scanSub?.cancel();
    if (_scanning) UniversalBle.stopScan();
    // 연결 자체는 앱 전역 상태이므로 페이지를 나가도 끊지 않는다.
    super.dispose();
  }

  void _onConnectionChanged() {
    if (mounted) setState(() {});
  }

  void _notify(String message) {
    if (!mounted) return;
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(content: Text(message)));
  }

  /// 우리 기기 여부 — 광고에 포함된 서비스 UUID로 판별 (이름은 보조).
  bool _isEswDevice(BleDevice device) =>
      device.services.any((s) => s.toLowerCase() == proto.serviceUuid) ||
      device.name == proto.eswLocalName;

  Future<void> _toggleScan() async {
    if (_scanning) {
      await UniversalBle.stopScan();
      await _scanSub?.cancel();
      _scanSub = null;
      if (mounted) setState(() => _scanning = false);
      return;
    }
    // Android 12+는 BLUETOOTH_SCAN/CONNECT를 런타임에도 받아야 스캔이 된다.
    // Windows/Linux/Web에서는 두 API 모두 항상 성공하므로 분기 없이 호출한다.
    if (!await _ensurePermissions()) return;
    setState(() {
      _devices.clear();
      _scanning = true;
    });
    _scanSub = UniversalBle.scanStream.listen(
      (device) {
        if (_isEswDevice(device)) {
          setState(() => _devices[device.deviceId] = device);
        }
      },
      onError: (Object e) {
        debugPrint('스캔 오류: $e');
        setState(() => _scanning = false);
        _notify('기기 검색 중 오류가 발생했습니다');
      },
    );
    try {
      await UniversalBle.startScan();
    } catch (e) {
      debugPrint('스캔 시작 실패: $e');
      setState(() => _scanning = false);
      _notify('블루투스를 켜고 다시 시도해 주세요');
    }
  }

  /// 권한이 없으면 요청한다. 사용자가 거부하면 예외가 나므로 안내 후 false.
  Future<bool> _ensurePermissions() async {
    try {
      if (!await UniversalBle.hasPermissions()) {
        await UniversalBle.requestPermissions();
      }
      return true;
    } catch (e) {
      debugPrint('블루투스 권한 거부됨: $e');
      _notify('블루투스 권한이 필요합니다 — 설정에서 허용해 주세요');
      return false;
    }
  }

  Future<void> _connect(BleDevice device) async {
    if (_busy) return;
    setState(() => _busy = true);
    try {
      if (_scanning) await _toggleScan();
      await _ble.connect(device);
      if (mounted) Navigator.of(context).maybePop(); // 연결되면 홈으로
    } catch (e) {
      debugPrint('연결 실패: $e');
      _notify('연결하지 못했습니다 — 선풍기 전원을 확인하고 다시 시도해 주세요');
    } finally {
      if (mounted) setState(() => _busy = false);
    }
  }

  Future<void> _disconnect() async {
    try {
      await _ble.disconnect();
    } catch (e) {
      debugPrint('연결 해제 실패: $e');
    }
  }

  /// 현재 연결된 기기 고정 카드 — 연결 중인 기기는 광고를 멈춰 스캔 목록에
  /// 안 잡히므로, 목록과 별개로 항상 최상단에 표시해 해제 진입점을 보장한다.
  Widget _buildConnectedCard() {
    final colors = Theme.of(context).colorScheme;
    return Card(
      margin: const EdgeInsets.fromLTRB(16, 12, 16, 4),
      color: colors.primaryContainer,
      child: ListTile(
        leading:
            Icon(Icons.bluetooth_connected, color: colors.onPrimaryContainer),
        title: Text(_ble.deviceName ?? proto.eswLocalName),
        subtitle: const Text('연결됨'),
        trailing: FilledButton.tonal(
          onPressed: _busy ? null : _disconnect,
          child: const Text('해제'),
        ),
      ),
    );
  }

  Widget _buildDeviceTile(BleDevice device) {
    final colors = Theme.of(context).colorScheme;
    return ListTile(
      leading: Icon(Icons.air, color: colors.primary),
      title: Text(device.name?.isNotEmpty == true
          ? device.name!
          : proto.eswLocalName),
      subtitle: Text(_signalLabel(device.rssi)),
      trailing: FilledButton(
        onPressed: _busy ? null : () => _connect(device),
        child: _busy
            ? const SizedBox(
                width: 16,
                height: 16,
                child: CircularProgressIndicator(strokeWidth: 2))
            : const Text('연결'),
      ),
    );
  }

  /// RSSI → 사람이 읽는 신호 세기.
  String _signalLabel(int? rssi) {
    if (rssi == null) return '신호 정보 없음';
    if (rssi >= -60) return '신호 강함';
    if (rssi >= -75) return '신호 보통';
    return '신호 약함 — 선풍기 가까이에서 연결하세요';
  }

  Widget _buildEmpty() {
    final colors = Theme.of(context).colorScheme;
    final text = Theme.of(context).textTheme;
    return Center(
      child: Padding(
        padding: const EdgeInsets.all(32),
        child: Column(
          mainAxisSize: MainAxisSize.min,
          children: [
            Icon(
              _scanning ? Icons.bluetooth_searching : Icons.bluetooth,
              size: 56,
              color: colors.outline,
            ),
            const SizedBox(height: 16),
            Text(
              _scanning ? '선풍기를 찾는 중...' : '주변의 선풍기를 찾아 연결합니다',
              style: text.titleMedium,
              textAlign: TextAlign.center,
            ),
            const SizedBox(height: 24),
            if (!_scanning)
              FilledButton.icon(
                onPressed: _busy ? null : _toggleScan,
                icon: const Icon(Icons.search),
                label: const Text('선풍기 찾기'),
              ),
          ],
        ),
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final devices = _devices.values
        // 연결된 기기는 위 고정 카드가 담당 — 목록과 중복 표시 방지.
        .where((d) => d.deviceId != _ble.deviceId)
        .toList()
      ..sort((a, b) => (b.rssi ?? -999).compareTo(a.rssi ?? -999));
    return Scaffold(
      appBar: AppBar(
        title: const Text('선풍기 연결'),
        actions: [
          if (_scanning || devices.isNotEmpty)
            TextButton.icon(
              onPressed: _busy ? null : _toggleScan,
              icon: Icon(_scanning ? Icons.stop : Icons.refresh),
              label: Text(_scanning ? '중지' : '다시 찾기'),
            ),
        ],
      ),
      body: Column(
        children: [
          if (_scanning) const LinearProgressIndicator(),
          if (_ble.isConnected) _buildConnectedCard(),
          Expanded(
            child: devices.isEmpty
                ? _buildEmpty()
                : ListView.builder(
                    padding: const EdgeInsets.symmetric(vertical: 8),
                    itemCount: devices.length,
                    itemBuilder: (context, i) => _buildDeviceTile(devices[i]),
                  ),
          ),
        ],
      ),
    );
  }
}
