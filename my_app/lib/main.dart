import 'package:flutter/material.dart';

import 'app.dart';
import 'services/demo_simulator.dart';
import 'services/fan_state_service.dart';

Future<void> main() async {
  WidgetsFlutterBinding.ensureInitialized();
  FanStateService.instance.init();
  await FanStateService.instance.load(); // 실패 시 기본값 (내부 try/catch)
  if (kDemoMode) DemoSimulator.start(); // --dart-define=DEMO=true 일 때만
  runApp(const EswFanApp());
}
