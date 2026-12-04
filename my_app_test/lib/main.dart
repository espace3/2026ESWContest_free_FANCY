import 'package:flutter/gestures.dart';
import 'package:flutter/material.dart';
import 'package:my_app/pages/home_page.dart';
import 'package:my_app/services/ble/ble_connection_service.dart';
import 'package:my_app/services/fan_state_service.dart';

import 'eval_logger.dart';
import 'log_page.dart';

/// FANCY 최종 평가용 앱.
///
/// 화면과 BLE·상태 로직은 제품 앱(my_app, path 의존성)의 코드를 그대로 쓴다.
/// 여기서 더하는 것은 셋뿐이다:
///  1. [EvalLogger]를 [BleConnectionService.tap]에 꽂아 명령·에코·연결을 CSV로 기록
///  2. 우하단 'LOG' 버튼 → 로그 화면 (⑦ 요약, 내보내기)
///  3. 우상단 TEST 띠 — 제품 앱과 헷갈리지 않게
///
/// applicationId 가 com.esw.fan.evaltest 라 제품 앱(com.esw.fan)과 따로 설치된다.
Future<void> main() async {
  WidgetsFlutterBinding.ensureInitialized();
  await EvalLogger.instance.init();
  BleConnectionService.instance.tap = EvalLogger.instance;
  FanStateService.instance.init();
  await FanStateService.instance.load();
  runApp(const EvalApp());
}

final _navigatorKey = GlobalKey<NavigatorState>();

/// 제품 앱 app.dart 의 _AppScrollBehavior 와 같다 (비공개라 다시 적음).
class _AppScrollBehavior extends MaterialScrollBehavior {
  const _AppScrollBehavior();

  @override
  Set<PointerDeviceKind> get dragDevices => {
        PointerDeviceKind.touch,
        PointerDeviceKind.mouse,
        PointerDeviceKind.trackpad,
        PointerDeviceKind.stylus,
      };
}

class EvalApp extends StatelessWidget {
  const EvalApp({super.key});

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'FANCY 평가',
      navigatorKey: _navigatorKey,
      scrollBehavior: const _AppScrollBehavior(),
      theme: ThemeData(
        colorScheme: ColorScheme.fromSeed(seedColor: Colors.teal),
        useMaterial3: true,
      ),
      home: const HomePage(),
      builder: (context, child) => Banner(
        message: 'TEST',
        location: BannerLocation.topEnd,
        color: Colors.deepOrange,
        child: Stack(
          children: [
            child!,
            Positioned(
              right: 12,
              bottom: 12 + MediaQuery.paddingOf(context).bottom,
              child: const _LogButton(),
            ),
          ],
        ),
      ),
    );
  }
}

/// 명령 수와 마지막 결과를 보여주는 작은 버튼 — 누르면 로그 화면.
class _LogButton extends StatelessWidget {
  const _LogButton();

  @override
  Widget build(BuildContext context) {
    final log = EvalLogger.instance;
    return ListenableBuilder(
      listenable: log,
      builder: (context, _) {
        final dot = switch (log.lastResult) {
          null => Colors.grey,
          'OK' => Colors.green,
          'TIMEOUT' => Colors.orange,
          _ => Colors.red,
        };
        return Material(
          color: Colors.black87,
          shape: const StadiumBorder(),
          elevation: 3,
          child: InkWell(
            customBorder: const StadiumBorder(),
            onTap: () => _navigatorKey.currentState
                ?.push(MaterialPageRoute(builder: (_) => const LogPage())),
            child: Padding(
              padding: const EdgeInsets.symmetric(horizontal: 12, vertical: 8),
              child: Row(
                mainAxisSize: MainAxisSize.min,
                children: [
                  Icon(Icons.circle, size: 10, color: dot),
                  const SizedBox(width: 6),
                  Text(
                    'LOG ${log.stats.total}',
                    style: const TextStyle(color: Colors.white, fontSize: 13),
                  ),
                ],
              ),
            ),
          ),
        );
      },
    );
  }
}
