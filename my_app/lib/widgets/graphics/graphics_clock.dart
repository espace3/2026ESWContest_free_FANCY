import 'dart:math' as math;

import 'package:flutter/scheduler.dart';
import 'package:flutter/widgets.dart';

/// 일러스트 애니메이션 전역 스위치.
///
/// 일러스트는 계속 움직이는 장식이라, 위젯 테스트의 `pumpAndSettle`이 끝나지
/// 않는다. 테스트는 이 값을 false로 두고 정지 화면으로 검증한다.
class GraphicsAnimation {
  GraphicsAnimation._();

  static bool enabled = true;
}

/// 매 프레임 경과 시간(dt, 초)을 넘겨주는 State 믹스인 — 일러스트들의 공용 시계.
mixin GraphicsClock<T extends StatefulWidget>
    on State<T>, SingleTickerProviderStateMixin<T> {
  Ticker? _ticker;
  Duration _last = Duration.zero;

  /// 누적 시간(초) — 주기 애니메이션의 위상으로 쓴다.
  double time = 0;

  /// 한 프레임 진행. 상태 필드를 갱신만 하면 된다 (setState는 믹스인이 부른다).
  void advance(double dt);

  @override
  void initState() {
    super.initState();
    if (!GraphicsAnimation.enabled) return;
    _ticker = createTicker((now) {
      // 화면 전환 등으로 프레임이 오래 끊긴 경우 한 번에 튀지 않게 제한.
      final dt = ((now - _last).inMicroseconds / 1e6).clamp(0.0, 0.05);
      _last = now;
      time += dt;
      advance(dt);
      setState(() {});
    })
      ..start();
  }

  @override
  void dispose() {
    _ticker?.dispose();
    super.dispose();
  }
}

/// [current]가 [target]을 시정수 1/[rate]초로 따라가게 한 다음 값 (관성 표현).
double ease(double current, double target, double dt, double rate) =>
    current + (target - current) * (1 - math.exp(-dt * rate));
