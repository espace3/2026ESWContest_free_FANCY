import 'package:flutter/material.dart';
import 'package:flutter/services.dart';
import 'package:my_app/services/ble/ble_connection_service.dart';
import 'package:share_plus/share_plus.dart';

import 'eval_logger.dart';

/// 평가 로그 화면 — ⑦ 요약, 최근 기록, 내보내기.
class LogPage extends StatelessWidget {
  const LogPage({super.key});

  @override
  Widget build(BuildContext context) {
    final log = EvalLogger.instance;
    return Scaffold(
      appBar: AppBar(
        title: const Text('평가 로그'),
        actions: [
          IconButton(
            tooltip: '요약 복사',
            icon: const Icon(Icons.copy),
            onPressed: () async {
              await Clipboard.setData(ClipboardData(text: log.summaryText()));
              if (context.mounted) _snack(context, '⑦ 요약을 복사했습니다');
            },
          ),
          IconButton(
            tooltip: '내보내기',
            icon: const Icon(Icons.share),
            onPressed: () => _share(context, allSessions: false),
          ),
          PopupMenuButton<String>(
            onSelected: (v) {
              if (v == 'all') _share(context, allSessions: true);
              if (v == 'new') _confirmNewSession(context);
            },
            itemBuilder: (_) => const [
              PopupMenuItem(value: 'all', child: Text('모든 세션 파일 내보내기')),
              PopupMenuItem(value: 'new', child: Text('새 세션 시작')),
            ],
          ),
        ],
      ),
      body: ListenableBuilder(
        listenable: Listenable.merge([log, BleConnectionService.instance]),
        builder: (context, _) {
          final rows = log.recent.reversed.toList();
          return Column(
            children: [
              _SummaryCard(log: log),
              const Divider(height: 1),
              Expanded(
                child: ListView.separated(
                  itemCount: rows.length,
                  separatorBuilder: (_, _) => const Divider(height: 1),
                  itemBuilder: (_, i) => _RowTile(cols: rows[i]),
                ),
              ),
            ],
          );
        },
      ),
    );
  }

  static void _snack(BuildContext context, String msg) {
    ScaffoldMessenger.of(context)
      ..hideCurrentSnackBar()
      ..showSnackBar(SnackBar(content: Text(msg)));
  }

  Future<void> _share(BuildContext context, {required bool allSessions}) async {
    final log = EvalLogger.instance;
    final files = allSessions ? log.logFiles() : [if (log.file != null) log.file!];
    if (files.isEmpty) return;
    final box = context.findRenderObject() as RenderBox?;
    await SharePlus.instance.share(ShareParams(
      files: [for (final f in files) XFile(f.path, mimeType: 'text/csv')],
      subject: 'FANCY 앱 로그',
      text: log.summaryText(),
      sharePositionOrigin: box == null ? null : box.localToGlobal(Offset.zero) & box.size,
    ));
  }

  Future<void> _confirmNewSession(BuildContext context) async {
    final ok = await showDialog<bool>(
      context: context,
      builder: (ctx) => AlertDialog(
        title: const Text('새 세션 시작'),
        content: const Text('새 로그 파일을 만들고 집계를 0부터 다시 셉니다.\n'
            '지금 파일은 그대로 남습니다 (모든 세션 내보내기로 꺼낼 수 있음).'),
        actions: [
          TextButton(onPressed: () => Navigator.pop(ctx, false), child: const Text('취소')),
          FilledButton(onPressed: () => Navigator.pop(ctx, true), child: const Text('시작')),
        ],
      ),
    );
    if (ok == true) EvalLogger.instance.newSession();
  }
}

class _SummaryCard extends StatelessWidget {
  const _SummaryCard({required this.log});

  final EvalLogger log;

  @override
  Widget build(BuildContext context) {
    final s = log.stats;
    final ble = BleConnectionService.instance;
    final t = Theme.of(context).textTheme;
    String pct(int n) => s.total == 0 ? '' : ' (${(n * 100 / s.total).toStringAsFixed(1)}%)';
    Widget line(String k, String v) => Padding(
          padding: const EdgeInsets.symmetric(vertical: 1),
          child: Row(children: [
            Expanded(child: Text(k, style: t.bodyMedium)),
            Text(v, style: t.bodyMedium?.copyWith(fontWeight: FontWeight.w600)),
          ]),
        );
    return Padding(
      padding: const EdgeInsets.fromLTRB(16, 12, 16, 12),
      child: Column(
        crossAxisAlignment: CrossAxisAlignment.start,
        children: [
          Text('⑦ 앱 응답 (현재 세션)', style: t.titleSmall),
          const SizedBox(height: 6),
          line('전체 명령 수', '${s.total}회'),
          line('에코백을 받은 명령 수', '${s.ok}회${pct(s.ok)}'),
          line('1 s 안에 에코백을 받은 수', '${s.within1s}회${pct(s.within1s)}'),
          line('최대 응답 시간', s.maxLatency == null ? '-' : '${s.maxLatency} ms'),
          line('p50 / p95',
              '${s.percentile(0.5) ?? '-'} / ${s.percentile(0.95) ?? '-'} ms'),
          line('TIMEOUT · MISMATCH · WRITE_FAIL',
              '${s.timeout} · ${s.mismatch} · ${s.writeFail}'),
          const SizedBox(height: 6),
          Text(
            '${ble.isConnected ? '연결됨: ${ble.deviceName ?? ble.deviceId}' : '연결 안 됨'}'
            '   ·   ${log.file?.uri.pathSegments.last ?? '-'}',
            style: t.bodySmall,
          ),
        ],
      ),
    );
  }
}

class _RowTile extends StatelessWidget {
  const _RowTile({required this.cols});

  final List<String> cols;

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    final t = Theme.of(context).textTheme;
    final type = cols[2];
    final time = cols[1];
    if (type == 'CMD') {
      final result = cols[11];
      final color = switch (result) {
        'OK' => Colors.green.shade700,
        'TIMEOUT' => Colors.orange.shade800,
        _ => colors.error,
      };
      final latency = cols[10].isEmpty ? '' : '${cols[10]} ms';
      return ListTile(
        dense: true,
        leading: Text('#${cols[3]}', style: t.labelLarge),
        title: Text('${cols[4]} ${cols[5]}'),
        subtitle: Text(
          [time, if (cols[14].isNotEmpty) cols[14]].join('  ·  '),
          maxLines: 2,
          overflow: TextOverflow.ellipsis,
        ),
        trailing: Column(
          mainAxisAlignment: MainAxisAlignment.center,
          crossAxisAlignment: CrossAxisAlignment.end,
          children: [
            Text(result, style: t.labelMedium?.copyWith(color: color, fontWeight: FontWeight.w700)),
            Text(latency, style: t.labelSmall),
          ],
        ),
      );
    }
    final text = switch (type) {
      'STATUS' => '수신 ${cols[5]}${cols[14].isEmpty ? '' : ' — ${cols[14]}'}',
      'CONN' => '연결 ${cols[4]} ${cols[14]}',
      _ => '${cols[2]} ${cols[14]}',
    };
    return ListTile(
      dense: true,
      leading: Icon(
        switch (type) {
          'STATUS' => Icons.call_received,
          'CONN' => Icons.bluetooth,
          _ => Icons.flag_outlined,
        },
        size: 18,
        color: colors.outline,
      ),
      title: Text(text, style: t.bodySmall),
      subtitle: Text(time, style: t.labelSmall),
    );
  }
}
