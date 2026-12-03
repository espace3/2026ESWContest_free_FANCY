import 'dart:math' as math;

import 'package:flutter/material.dart';

import 'graphics_clock.dart';
import 'person_shape.dart';

/// 이동 감지 표시색 — target_mode_page의 상태 카드와 같은 주의색.
const _amber = Color(0xFFB26A00);

/// 객체 인식 상태 카드 오른쪽의 작은 카메라 뷰 일러스트.
///
/// 상태 카드를 그림으로 한 번 더 보여주는 용도라 세 가지 장면만 그린다:
///  - 인식 중(true) → 사람 실루엣에 추적 박스가 잠긴다.
///  - 대기(null)/대상 없음(false) → 흐린 실루엣 위로 스캔 라인이 훑는다.
///  - 이동 감지 → 주황색 실루엣이 다리를 벌린 걷는 자세로 바뀐다.
///    (계속 흔들리는 잔상은 산만해서 쓰지 않는다 — 자세는 전환 때 한 번만 움직임.)
class RecognitionGraphic extends StatefulWidget {
  const RecognitionGraphic({
    super.key,
    required this.recognized,
    required this.moving,
    this.width = 120,
    this.height = 104,
  });

  final bool? recognized;
  final bool moving;
  final double width, height;

  @override
  State<RecognitionGraphic> createState() => _RecognitionGraphicState();
}

class _RecognitionGraphicState extends State<RecognitionGraphic>
    with SingleTickerProviderStateMixin, GraphicsClock {
  double _lock = 0; // 0~1, 추적 박스가 잠기는 정도
  double _walk = 0; // 0~1, 걷는 자세(다리 벌림) 정도

  bool get _tracking => widget.recognized == true;

  @override
  void initState() {
    super.initState();
    if (!GraphicsAnimation.enabled) {
      _lock = _tracking ? 1 : 0;
      _walk = _tracking && widget.moving ? 1 : 0;
    }
  }

  @override
  void advance(double dt) {
    _lock = ease(_lock, _tracking ? 1 : 0, dt, 5);
    _walk = ease(_walk, _tracking && widget.moving ? 1 : 0, dt, 6);
  }

  @override
  Widget build(BuildContext context) {
    return SizedBox(
      width: widget.width,
      height: widget.height,
      child: CustomPaint(
        painter: _RecognitionPainter(
          colors: Theme.of(context).colorScheme,
          textStyle:
              Theme.of(context).textTheme.labelSmall ?? const TextStyle(),
          recognized: widget.recognized,
          moving: widget.moving,
          lock: _lock,
          walk: _walk,
          time: time,
        ),
      ),
    );
  }
}

class _RecognitionPainter extends CustomPainter {
  _RecognitionPainter({
    required this.colors,
    required this.textStyle,
    required this.recognized,
    required this.moving,
    required this.lock,
    required this.walk,
    required this.time,
  });

  final ColorScheme colors;
  final TextStyle textStyle;
  final bool? recognized;
  final bool moving;
  final double lock, walk, time;

  bool get _tracking => recognized == true;
  Color get _accent => _tracking && moving ? _amber : colors.primary;

  @override
  void paint(Canvas canvas, Size size) {
    final rframe = RRect.fromRectAndRadius(
        Offset.zero & size, const Radius.circular(12));
    canvas.save();
    canvas.clipRRect(rframe);
    canvas.drawRRect(rframe, Paint()..color = colors.surfaceContainerHigh);

    // 태그 줄(상단 22) 아래에 실루엣을 둔다.
    final top = 26.0;
    final h = size.height - top - 8;
    final person = _PersonGeom(size.width / 2, top, h);
    final fill = _tracking
        ? _accent.withValues(alpha: 0.4 + 0.3 * lock)
        : colors.outline.withValues(alpha: recognized == null ? 0.2 : 0.12);
    _paintPerson(canvas, person, fill);

    if (lock > 0.02) {
      _paintTrackBox(canvas, person.bounds.inflate(5 + (1 - lock) * 14));
    }
    if (!_tracking) _paintScanLine(canvas, size);
    _paintTag(canvas, size);
    canvas.restore();

    canvas.drawRRect(
      rframe,
      Paint()
        ..style = PaintingStyle.stroke
        ..color = colors.outlineVariant,
    );
  }

  /// 부위 조작 그림(BodyPartFigure)과 **같은 실루엣**(person_shape.dart)을
  /// 기준 좌표 → 화면으로 늘려 그린다. 이동 감지 때만 두 다리를 살짝 벌린다.
  void _paintPerson(Canvas canvas, _PersonGeom g, Color color) {
    // 반투명 색으로 조각마다 칠하면 겹치는 곳(골반·다리)이 진해진다 — 한
    // 레이어에 불투명으로 그린 뒤 레이어째 투명도를 입힌다.
    canvas.saveLayer(
        null, Paint()..color = Color.fromRGBO(0, 0, 0, color.a));
    _paintPersonOpaque(canvas, g, color.withValues(alpha: 1));
    canvas.restore();
  }

  void _paintPersonOpaque(Canvas canvas, _PersonGeom g, Color color) {
    final p = Paint()..color = color;
    final k = g.k;
    void drawShape(Rect base, Path Function(Size) build) {
      canvas.save();
      canvas.translate(g.origin.dx + base.left * k, g.origin.dy + base.top * k);
      canvas.drawPath(build(base.size * k), p);
      canvas.restore();
    }

    drawShape(headRect, headPath);
    drawShape(upperRect, upperWithArmsPath);
    if (walk < 0.01) {
      drawShape(lowerRect, lowerPath);
      return;
    }
    // 걷는 자세 — 골반은 그대로, 두 다리를 골반 안쪽 지점을 축으로 바깥으로.
    final lx = g.origin.dx + lowerRect.left * k;
    final ly = g.origin.dy + lowerRect.top * k;
    final w = lowerRect.width * k, h = lowerRect.height * k;
    final gap = 4 * k, legW = (w - gap) / 2;
    canvas.drawRRect(
        RRect.fromRectAndRadius(
            Rect.fromLTWH(lx, ly, w, h * 0.4), Radius.circular(6 * k)),
        p);
    final spread = walk * 0.14; // 최대 약 8° — 살짝 벌린 걸음
    for (final side in const [-1.0, 1.0]) {
      canvas.save();
      final pivotX = lx + w / 2 + side * (gap / 2 + legW / 2);
      canvas.translate(pivotX, ly + h * 0.2);
      canvas.rotate(-side * spread);
      canvas.drawRRect(
        RRect.fromRectAndRadius(
          Rect.fromLTWH(-legW / 2, -h * 0.2, legW, h),
          Radius.circular(12 * k),
        ),
        p,
      );
      canvas.restore();
    }
  }

  /// 인식 박스 — 네 모서리 브래킷. 잠기는 동안 바깥에서 조여든다.
  void _paintTrackBox(Canvas canvas, Rect box) {
    final p = Paint()
      ..style = PaintingStyle.stroke
      ..strokeWidth = 2.5
      ..strokeCap = StrokeCap.round
      ..color = _accent.withValues(alpha: lock);
    const c = 9.0;
    for (final (corner, dx, dy) in [
      (box.topLeft, 1.0, 1.0),
      (box.topRight, -1.0, 1.0),
      (box.bottomLeft, 1.0, -1.0),
      (box.bottomRight, -1.0, -1.0),
    ]) {
      canvas.drawLine(corner, corner + Offset(c * dx, 0), p);
      canvas.drawLine(corner, corner + Offset(0, c * dy), p);
    }
  }

  /// 대상을 찾는 중 — 프레임을 위아래로 훑는 스캔 라인.
  void _paintScanLine(Canvas canvas, Size size) {
    final t = (math.sin(time * 1.4) + 1) / 2;
    final y = size.height * (0.08 + 0.86 * t);
    final band = Rect.fromLTWH(0, y - 10, size.width, 20);
    canvas.drawRect(
      band,
      Paint()
        ..shader = LinearGradient(
          begin: Alignment.topCenter,
          end: Alignment.bottomCenter,
          colors: [
            colors.primary.withValues(alpha: 0),
            colors.primary.withValues(alpha: 0.2),
            colors.primary.withValues(alpha: 0),
          ],
        ).createShader(band),
    );
    canvas.drawLine(
      Offset(0, y),
      Offset(size.width, y),
      Paint()
        ..color = colors.primary.withValues(alpha: 0.6)
        ..strokeWidth = 1.2,
    );
  }

  /// 상단 상태 태그 (카메라 OSD 느낌).
  void _paintTag(Canvas canvas, Size size) {
    final (label, color) = switch (recognized) {
      true when moving => ('MOVING', _amber),
      true => ('TRACKING', colors.primary),
      false => ('NO TARGET', colors.outline),
      null => ('SCANNING', colors.outline),
    };
    final tp = TextPainter(
      text: TextSpan(
        text: label,
        style: textStyle.copyWith(
            color: color,
            fontSize: 9,
            fontWeight: FontWeight.w700,
            letterSpacing: 1),
      ),
      textDirection: TextDirection.ltr,
    )..layout(maxWidth: size.width - 22);
    canvas.drawCircle(const Offset(11, 12), 3,
        Paint()..color = _tracking ? Colors.redAccent : color.withValues(alpha: 0.5));
    tp.paint(canvas, Offset(18, 12 - tp.height / 2));
  }

  @override
  bool shouldRepaint(_RecognitionPainter old) => true; // 스캔 라인이 매 프레임 움직인다
}

/// 카메라 뷰 안의 실루엣 배치 — 세로 길이 [h]에 맞춰 person_shape 기준
/// 좌표(폭 100 × 높이 262)를 늘린다.
class _PersonGeom {
  _PersonGeom(double cx, double top, double h)
      : k = h / personBaseHeight,
        origin = Offset(cx - personBaseWidth / 2 * (h / personBaseHeight), top);

  /// 기준 좌표 1 = 화면 [k]px.
  final double k;

  /// 기준 좌표 (0, 0)의 화면 위치.
  final Offset origin;

  /// 어깨(팔 포함) 폭 기준 외곽 — 추적 박스 위치.
  Rect get bounds => Rect.fromLTWH(origin.dx + upperRect.left * k, origin.dy,
      upperRect.width * k, personBaseHeight * k);
}
