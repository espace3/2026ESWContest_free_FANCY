import 'package:flutter/painting.dart';

/// 사람 실루엣 공용 기하 — 몸통 옆에 둥근 막대 팔이 11자로 붙고, 팔과 몸통
/// 사이·두 다리 사이가 좁은 틈으로 갈라진 픽토그램 형태.
///
/// 기준 좌표계: 폭 [personBaseWidth] × 높이 [personBaseHeight]. 부위 그림
/// (BodyPartFigure)과 카메라 뷰(RecognitionGraphic)가 같은 비율을 쓴다.
/// 각 Path 함수는 해당 Rect 크기([Size])에 맞춰 늘려 그린다(클리퍼용).
const personBaseWidth = 100.0;
const personBaseHeight = 262.0;

/// 머리.
const headRect = Rect.fromLTWH(27, 0, 46, 46);

/// 상체 + 팔 실루엣 (어깨 폭 98 = 팔 16 + 틈 2 + 몸통 62 + 틈 2 + 팔 16).
const upperRect = Rect.fromLTWH(1, 50, 98, 100);

/// 몸통만 (팔 제외) — 상체 확대 프레임과 상체 글자 위치의 기준.
const torsoRect = Rect.fromLTWH(19, 50, 62, 88);

/// 하체 — 몸통(62)보다 조금 넓게(66) 해 다리를 살짝 통통하게.
const lowerRect = Rect.fromLTWH(17, 142, 66, 120);

Path headPath(Size s) => Path()..addOval(Offset.zero & s);

/// 상체 + 팔: 몸통 양옆에 팔을 11자로 세운다. 팔과 몸통 사이는 위에서 아래까지
/// 가는 틈(2)으로 갈라지고, 팔 아랫끝은 몸통 아래보다 조금 더 내려온다.
/// 어깨: 팔 윗면을 몸통 윗면과 같은 높이로 평평하게 두고, **바깥 모서리만 팔 폭
/// 반경(16)의 4분원**으로 깎는다 — 반원 끝(막대 끝처럼 보임) 대신 어깨선이 몸통
/// 윗면에서 바깥으로 둥글게 떨어진다. 몸통 윗모서리는 거의 각지게(반경 3).
Path upperWithArmsPath(Size s) {
  final k = s.width / upperRect.width;
  Rect r(double l, double t, double w, double h) =>
      Rect.fromLTWH(l * k, t * k, w * k, h * k);
  Radius c(double v) => Radius.circular(v * k);

  final torso = Path()
    ..addRRect(RRect.fromRectAndCorners(r(18, 0, 62, 88),
        topLeft: c(3), topRight: c(3), bottomLeft: c(6), bottomRight: c(6)));
  final arms = Path()
    ..addRRect(RRect.fromRectAndCorners(r(0, 0, 16, 100),
        topLeft: c(16), bottomLeft: c(8), bottomRight: c(8))) // 왼 어깨 4분원
    ..addRRect(RRect.fromRectAndCorners(r(82, 0, 16, 100),
        topRight: c(16), bottomLeft: c(8), bottomRight: c(8))); // 오른 어깨
  return Path.combine(PathOperation.union, torso, arms);
}

/// 몸통만 — 상체 확대 프레임 모양.
Path torsoPath(Size s) {
  final k = s.width / torsoRect.width;
  return Path()
    ..addRRect(RRect.fromRectAndCorners(
      Offset.zero & s,
      topLeft: Radius.circular(3 * k),
      topRight: Radius.circular(3 * k),
      bottomLeft: Radius.circular(6 * k),
      bottomRight: Radius.circular(6 * k),
    ));
}

/// 하체 — 골반 + 두 다리 (아래 가운데가 갈라진 바지 모양).
Path lowerPath(Size s) {
  final k = s.width / lowerRect.width;
  final gap = 4 * k;
  final hip = Path()
    ..addRRect(RRect.fromRectAndRadius(
        Rect.fromLTWH(0, 0, s.width, s.height * 0.4), Radius.circular(6 * k)));
  final legs = Path()
    ..addRRect(RRect.fromRectAndRadius(
        Rect.fromLTWH(0, 0, (s.width - gap) / 2, s.height),
        Radius.circular(12 * k)))
    ..addRRect(RRect.fromRectAndRadius(
        Rect.fromLTWH((s.width + gap) / 2, 0, (s.width - gap) / 2, s.height),
        Radius.circular(12 * k)));
  return Path.combine(PathOperation.union, hip, legs);
}
