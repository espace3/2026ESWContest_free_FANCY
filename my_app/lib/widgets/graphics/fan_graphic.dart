import 'dart:math' as math;

import 'package:flutter/material.dart';

import 'graphics_clock.dart';

/// 기본 모드 선풍기 일러스트.
///
///  - 바람 세기(0~3) → 날개 회전 속도 + 앞으로 퍼지는 바람 물결 개수/속도.
///    켜고 끌 때 관성을 두어 서서히 돌고 서서히 멈춘다.
///  - 회전 모드 + 세기 1단 이상 → 헤드가 좌우 ±60°를 왕복한다. 실제 각도를
///    받는 게 아니라 흉내 애니메이션이다(BLE로 각도가 오지 않음).
///    정지(0)면 회전 모드여도 헤드를 세운다 (바람 없이 고개만 돌지 않음). 정면 그림에서 yaw를
///    가로 압축(cos)으로 표현하고, 목 아래 납작한 호에 현재 방향을 표시한다(사용자 기준 좌/우).
///
/// 실제 선풍기 상태를 읽지 않는 순수 표시용이다 — 화면의 설정값을 그린다.
class FanGraphic extends StatefulWidget {
  const FanGraphic({
    super.key,
    required this.strength,
    required this.oscillating,
    this.height = 215,
  });

  final int strength;
  final bool oscillating;
  final double height;

  @override
  State<FanGraphic> createState() => _FanGraphicState();
}

class _FanGraphicState extends State<FanGraphic>
    with SingleTickerProviderStateMixin, GraphicsClock {
  /// 단계별 날개 회전수 (rev/s) — 실제 rpm이 아니라 눈으로 구분되는 값.
  static const _revPerSec = [0.0, 0.7, 1.4, 2.4];

  /// 좌우 회전 반각 — 0° 기준 ±60° (RPi 회전 스윕 반각 `--rotate-span` 기본값과
  /// 같다). 흉내 애니메이션이라 실제 헤드 위치와 위상은 맞지 않는다.
  /// 링 표시기는 90° 넘는 값도 그릴 수 있어, 범위가 늘면 이 값만 바꾸면 된다.
  static const _swingHalfAngle = math.pi / 3; // 60°

  /// 좌우 회전 한 주기(초).
  static const _swingPeriod = 10.0;

  double _bladeAngle = 0;
  double _bladeSpeed = 0; // rev/s (관성 적용 현재값)
  double _swingPhase = 0;
  double _swingAmp = 0; // 0~1, 회전 모드 진입/해제를 부드럽게
  double _wind = 0; // 0~3, 바람 물결 세기
  double _ringPhase = 0; // 바람 물결 위상 (속도를 적분 — 세기 변경 시 튐 방지)

  /// 실제로 좌우 회전 중인가 — 회전 모드여도 정지면 돌지 않는다.
  bool get _swinging => widget.oscillating && widget.strength > 0;

  @override
  void initState() {
    super.initState();
    // 애니메이션이 꺼진 환경(테스트)에서도 설정값이 반영된 정지 화면을 그린다.
    if (!GraphicsAnimation.enabled) {
      _bladeSpeed = _revPerSec[widget.strength.clamp(0, 3)];
      _swingAmp = _swinging ? 1 : 0;
      _wind = widget.strength.toDouble();
    }
  }

  @override
  void advance(double dt) {
    final target = _revPerSec[widget.strength.clamp(0, 3)];
    // 가속은 빠르게, 감속(관성)은 느리게.
    _bladeSpeed = ease(_bladeSpeed, target, dt, target > _bladeSpeed ? 2.5 : 1.0);
    _bladeAngle = (_bladeAngle + _bladeSpeed * 2 * math.pi * dt) % (2 * math.pi);

    _swingAmp = ease(_swingAmp, _swinging ? 1 : 0, dt, 1.2);
    if (_swingAmp > 0.001) _swingPhase += dt * 2 * math.pi / _swingPeriod;

    _wind = ease(_wind, widget.strength.toDouble(), dt, 2.0);
    // 위상을 `time × 속도`로 구하면 속도가 바뀌는 순간 위상 전체가 점프해
    // 물결이 버벅인다 — 프레임마다 속도만큼 누적한다.
    _ringPhase = (_ringPhase + dt * (0.25 + 0.2 * _wind)) % 1.0;
  }

  @override
  Widget build(BuildContext context) {
    return SizedBox(
      height: widget.height,
      width: double.infinity,
      child: CustomPaint(
        painter: _FanPainter(
          colors: Theme.of(context).colorScheme,
          bladeAngle: _bladeAngle,
          bladeSpeed: _bladeSpeed,
          yaw: math.sin(_swingPhase) * _swingHalfAngle * _swingAmp,
          swingAmp: _swingAmp,
          wind: _wind,
          ringPhase: _ringPhase,
        ),
      ),
    );
  }
}

class _FanPainter extends CustomPainter {
  _FanPainter({
    required this.colors,
    required this.bladeAngle,
    required this.bladeSpeed,
    required this.yaw,
    required this.swingAmp,
    required this.wind,
    required this.ringPhase,
  });

  final ColorScheme colors;
  final double bladeAngle, bladeSpeed, yaw, swingAmp, wind, ringPhase;

  @override
  void paint(Canvas canvas, Size size) {
    final r = math.min(size.width, size.height) * 0.30; // 보호망 반지름
    final head = Offset(size.width / 2, r + 34);

    _paintWind(canvas, head, r, size);
    // 목 끝 = 각도 호의 중심 (헤드 위에 있던 호를 목 아래로 상하 대칭 이동).
    final pivot = Offset(head.dx, head.dy + r + 26);
    _paintSwingGauge(canvas, pivot, r, front: false); // 목 뒤쪽 반원
    _paintStand(canvas, head, pivot);
    _paintSwingGauge(canvas, pivot, r, front: true); // 목 앞쪽 반원
    _paintHead(canvas, head, r);
  }

  /// 헤드 앞쪽으로 퍼지는 동심 물결. 회전 중이면 바라보는 쪽으로 흘러간다.
  void _paintWind(Canvas canvas, Offset head, double r, Size size) {
    if (wind < 0.02) return;
    final rings = 3;
    final drift = math.sin(yaw) * size.width * 0.35;
    // 헤드가 뒤로 돌수록(90° 넘어) 바람이 사용자 반대쪽이라 물결을 흐리게.
    final facing = 0.5 + 0.5 * math.cos(yaw);
    for (var i = 0; i < rings; i++) {
      final t = (ringPhase + i / rings) % 1.0; // 0 → 1 (생성 → 소멸)
      final radius = r * (1.0 + t * 0.6); // 위쪽이 화면 밖으로 잘리지 않는 범위
      final alpha = (1 - t) * (wind / 3).clamp(0.0, 1.0) * 0.55 * facing;
      final center = head + Offset(drift * t, 0);
      canvas.drawCircle(
        center,
        radius,
        Paint()
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2 + wind
          ..color = colors.primary.withValues(alpha: alpha),
      );
    }
  }

  /// 헤드 아래 목(기둥)만 — 받침대는 그리지 않는다 (헤드에 시선이 가도록).
  void _paintStand(Canvas canvas, Offset head, Offset pivot) {
    final neck = RRect.fromRectAndRadius(
      Rect.fromLTRB(head.dx - 7, head.dy, head.dx + 7, pivot.dy + 4),
      const Radius.circular(7),
    );
    canvas.drawRRect(neck, Paint()..color = colors.surfaceContainerHighest);
    canvas.drawRRect(
      neck,
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 1.5
        ..color = colors.outlineVariant,
    );
  }

  /// 목 아래의 각도 링 — 위에서 본 회전 궤도를 정면 원근(납작한 타원)으로 그린
  /// 전체 원. 회전 모드에서만 나타나 현재 방향을 점으로 가리킨다.
  ///
  /// 회전 반각이 90°를 넘으면(헤드가 뒤를 봄) 점이 링 뒤쪽으로 넘어가므로 호가
  /// 아니라 전체 링으로 그린다. 범위는 따로 표시하지 않는다(바뀔 수 있음) —
  /// 앞쪽 가운데 눈금이 정면. 뒤쪽 반원은 목 뒤에, 앞쪽 반원은 목 앞에 그려
  /// 링이 목을 감싸 보이게 한다 ([front]로 두 번 나눠 호출).
  /// 좌/우는 **사용자(화면을 보는 사람) 기준** — 점이 오른쪽이면 헤드도
  /// 오른쪽으로 돌아 있고, 바람 물결도 오른쪽으로 흘러간다.
  void _paintSwingGauge(Canvas canvas, Offset pivot, double r,
      {required bool front}) {
    if (swingAmp < 0.02) return;
    final a = r * 0.75, b = 12.0; // 타원 반지름 (가로/세로)
    final ring = Rect.fromCenter(center: pivot, width: a * 2, height: b * 2);
    canvas.drawArc(
      ring,
      front ? 0 : math.pi, // 앞쪽 = 아래 반원, 뒤쪽 = 위 반원
      math.pi,
      false,
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = front ? 3 : 2
        ..strokeCap = StrokeCap.round
        ..color = colors.outline
            .withValues(alpha: (front ? 0.35 : 0.22) * swingAmp),
    );
    if (front) {
      // 정면 눈금.
      canvas.drawLine(
        pivot + Offset(0, b - 4),
        pivot + Offset(0, b + 4),
        Paint()
          ..strokeWidth = 2
          ..color = colors.outline.withValues(alpha: 0.6 * swingAmp),
      );
    }
    // 현재 방향 — 각도 θ = π/2(정면) − yaw. 뒤쪽이면 작고 흐리게(원근).
    final t = math.pi / 2 - yaw;
    final onFront = math.sin(t) >= 0;
    if (onFront != front) return;
    final dot = pivot + Offset(a * math.cos(t), b * math.sin(t));
    canvas.drawCircle(
      dot,
      front ? 6 : 4.5,
      Paint()
        ..color = colors.primary.withValues(alpha: (front ? 1 : 0.6) * swingAmp),
    );
  }

  void _paintHead(Canvas canvas, Offset head, double r) {
    canvas.save();
    canvas.translate(head.dx + math.sin(yaw) * r * 0.25, head.dy);
    // 정면에서 본 yaw — 가로로 눌려 보이게 (옆을 볼 때도 납작해지지 않게 하한).
    // 90°를 넘으면 헤드 뒷면이 보인다 (날개를 흐리게 + 모터 덮개).
    final back = math.cos(yaw) < 0;
    canvas.scale(math.max(math.cos(yaw).abs(), 0.3), 1);

    // 모터 하우징 (헤드 뒤).
    canvas.drawCircle(Offset.zero, r * 1.02,
        Paint()..color = colors.surfaceContainerHigh);

    // 날개 — 빨리 돌수록 흐려지고, 뒤에 잔상 원판이 짙어진다.
    final blur = (bladeSpeed / 2.4).clamp(0.0, 1.0);
    canvas.drawCircle(
      Offset.zero,
      r * 0.92,
      Paint()
        ..shader = RadialGradient(colors: [
          colors.primary.withValues(alpha: 0.35 * blur),
          colors.primary.withValues(alpha: 0.10 * blur),
        ]).createShader(Rect.fromCircle(center: Offset.zero, radius: r)),
    );
    final bladePaint = Paint()
      ..color = colors.primary
          .withValues(alpha: (0.9 - 0.55 * blur) * (back ? 0.4 : 1));
    for (var i = 0; i < 5; i++) {
      canvas.save();
      canvas.rotate(bladeAngle + i * 2 * math.pi / 5);
      canvas.drawPath(_bladePath(r * 0.88), bladePaint);
      canvas.restore();
    }

    // 보호망: 테두리 + 방사형 살.
    final grill = Paint()
      ..style = PaintingStyle.stroke
      ..color = colors.outline.withValues(alpha: 0.55)
      ..strokeWidth = 1.2;
    for (var i = 0; i < 24; i++) {
      final a = i * 2 * math.pi / 24;
      canvas.drawLine(Offset(math.cos(a), math.sin(a)) * r * 0.22,
          Offset(math.cos(a), math.sin(a)) * r, grill);
    }
    canvas.drawCircle(Offset.zero, r * 0.6, grill);
    canvas.drawCircle(
      Offset.zero,
      r,
      Paint()
        ..style = PaintingStyle.stroke
        ..strokeWidth = 4
        ..color = colors.outline,
    );

    if (back) {
      // 뒷면 — 허브 대신 모터 덮개.
      canvas.drawCircle(Offset.zero, r * 0.42,
          Paint()..color = colors.surfaceContainerHighest);
      canvas.drawCircle(
        Offset.zero,
        r * 0.42,
        Paint()
          ..style = PaintingStyle.stroke
          ..strokeWidth = 2
          ..color = colors.outline,
      );
    } else {
      // 허브 (제조사 로고 자리).
      canvas.drawCircle(Offset.zero, r * 0.2, Paint()..color = colors.primary);
      canvas.drawCircle(
          Offset.zero, r * 0.09, Paint()..color = colors.onPrimary);
    }
    canvas.restore();
  }

  /// 허브에서 뻗는 물방울형 날개 하나 (12시 방향 기준, 약간 휘어짐).
  Path _bladePath(double len) => Path()
    ..moveTo(0, 0)
    ..cubicTo(len * 0.45, -len * 0.2, len * 0.42, -len * 0.85, len * 0.05, -len)
    ..cubicTo(-len * 0.3, -len * 0.9, -len * 0.25, -len * 0.3, 0, 0)
    ..close();

  @override
  bool shouldRepaint(_FanPainter old) =>
      old.bladeAngle != bladeAngle ||
      old.yaw != yaw ||
      old.wind != wind ||
      old.ringPhase != ringPhase ||
      old.colors != colors;
}
