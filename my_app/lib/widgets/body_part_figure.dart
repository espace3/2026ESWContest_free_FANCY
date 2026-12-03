import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import 'graphics/person_shape.dart';

/// 부위 하나의 정의 — 풍량 Characteristic의 대상 바이트(ble_protocol.md 3.3),
/// 실루엣 위의 모양, 누르고 있을 때 띄우는 확대 프레임.
class _PartSpec {
  const _PartSpec({
    required this.target,
    required this.name,
    required this.rect,
    required this.clip,
    required this.contentAlign,
    required this.popupRect,
    required this.popupClip,
    required this.popupAlign,
    required this.zoom,
  });

  final int target;
  final String name;

  /// 실루엣 조각 (누르는 영역이기도 하다).
  final Rect rect;
  final Path Function(Size) clip;
  final Alignment contentAlign;

  /// 누르고 있는 동안 위에 띄우는 별도 프레임. 상체는 팔 없는 몸통만 띄운다.
  final Rect popupRect;
  final Path Function(Size) popupClip;
  final Alignment popupAlign;
  final double zoom;
}

const _parts = [
  _PartSpec(
    target: 0x01,
    name: '머리',
    rect: headRect,
    clip: headPath,
    contentAlign: Alignment.center,
    popupRect: headRect,
    popupClip: headPath,
    popupAlign: Alignment.center,
    zoom: 1.9,
  ),
  _PartSpec(
    target: 0x02,
    name: '상체',
    rect: upperRect, // 팔 포함 — 팔을 눌러도 상체가 조작된다
    clip: upperWithArmsPath,
    // 글자는 팔 사이 몸통 가운데에 (실루엣 세로 50~150 중 몸통 중심 94).
    contentAlign: Alignment(0, -0.12),
    popupRect: torsoRect,
    popupClip: torsoPath,
    popupAlign: Alignment.center,
    zoom: 1.45,
  ),
  _PartSpec(
    target: 0x03,
    name: '하체',
    rect: lowerRect,
    clip: lowerPath,
    contentAlign: Alignment(0, -0.68),
    popupRect: lowerRect,
    popupClip: lowerPath,
    popupAlign: Alignment(0, -0.68),
    zoom: 1.35,
  ),
];

/// 부위 인식 모드의 부위별 바람 세기 조작 — 사람 모양 그림.
///
///  - 실루엣은 픽토그램처럼 어깨·팔·몸통이 이어진 형태(person_shape.dart —
///    카메라 뷰 그림과 같은 모양).
///  - 부위(머리/상체/하체)를 **누르고 있는 동안** 그 부위의 별도 프레임이
///    실루엣 위에 확대되어 뜨고 나머지는 흐려진다. 상체는 팔 없이 몸통만 뜬다.
///    누른 채 **좌우로 밀면** 정지 ↔ 1단 ↔ 2단 ↔ 3단(오른쪽 = 세게), 손을 떼면
///    프레임이 사라진다.
///  - 부위 색 농도 = 세기. [enabled]가 false(부위 모드 OFF)면 회색 비활성으로
///    보이기만 한다 — 어떤 설정이 있는지 미리 보이고, 켜면 그대로 적용된다.
class BodyPartFigure extends StatefulWidget {
  const BodyPartFigure({
    super.key,
    required this.enabled,
    required this.levelOf,
    required this.onChanged,
    this.height = 290,
  });

  final bool enabled;

  /// 대상 바이트(0x01 머리 / 0x02 상체 / 0x03 하체) → 현재 세기(0~3).
  final int Function(int target) levelOf;
  final void Function(int target, int level) onChanged;
  final double height;

  /// 테스트에서 부위를 찾기 위한 키.
  static Key partKey(int target) => ValueKey('body-part-$target');

  @override
  State<BodyPartFigure> createState() => _BodyPartFigureState();
}

class _BodyPartFigureState extends State<BodyPartFigure> {
  /// 누르고 있는 부위의 대상 바이트 (null = 없음).
  int? _active;

  /// 드래그 누적 거리 — 한 단계 넘길 때마다 그만큼 덜어낸다.
  double _dragAcc = 0;
  static const _dragStep = 32.0;

  /// 최근 변경 방향(+1 세게 / -1 약하게) — 숫자 전환 애니메이션 방향.
  int _lastDir = 1;

  @override
  void didUpdateWidget(BodyPartFigure old) {
    super.didUpdateWidget(old);
    if (!widget.enabled) _active = null;
  }

  void _press(int target) {
    if (!widget.enabled) return;
    _dragAcc = 0;
    setState(() => _active = target);
  }

  void _release() {
    if (_active != null) setState(() => _active = null);
  }

  void _step(int target, int dir) {
    final current = widget.levelOf(target);
    final next = (current + dir).clamp(0, 3);
    if (next == current) return;
    HapticFeedback.selectionClick();
    _lastDir = dir;
    widget.onChanged(target, next);
  }

  void _onDragUpdate(int target, DragUpdateDetails d) {
    _dragAcc += d.delta.dx;
    while (_dragAcc.abs() >= _dragStep) {
      final dir = _dragAcc > 0 ? 1 : -1;
      _dragAcc -= dir * _dragStep;
      _step(target, dir);
    }
  }

  /// 세기별 채움색과 글자색.
  (Color, Color) _colors(ColorScheme colors, int level) {
    if (!widget.enabled) return (colors.surfaceContainerHigh, colors.outline);
    if (level == 0) {
      return (colors.surfaceContainerHighest, colors.onSurfaceVariant);
    }
    // 세기가 셀수록 진하게 (1단 연하게 → 3단 primary).
    final fill =
        Color.lerp(colors.primaryContainer, colors.primary, (level - 1) / 2)!;
    return (fill, level >= 2 ? colors.onPrimary : colors.onPrimaryContainer);
  }

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    // 위 여백 12 + 아래 안내 문구 자리 48 — 하체 프레임이 확대돼도(아래로 약
    // 22dp) 문구와 겹치지 않게.
    final scale = (widget.height - 60) / personBaseHeight;
    final figW = personBaseWidth * scale;

    // 확대 프레임은 누르고 있는 부위만 보이지만, 사라질 때 줄어드는
    // 애니메이션을 위해 항상 트리에 두고, 누른 부위를 맨 위로.
    final popupOrder = [..._parts]
      ..sort((a, b) => (a.target == _active ? 1 : 0)
          .compareTo(b.target == _active ? 1 : 0));

    return SizedBox(
      height: widget.height,
      child: LayoutBuilder(builder: (context, box) {
        final left = (box.maxWidth - figW) / 2;
        const top = 12.0;
        Rect place(Rect r) => Rect.fromLTWH(left + r.left * scale,
            top + r.top * scale, r.width * scale, r.height * scale);
        return Stack(
          clipBehavior: Clip.none,
          children: [
            // 왼쪽 부위 이름 — 누르고 있는 부위는 강조.
            for (final p in _parts)
              Positioned(
                left: 0,
                width: (left - 28).clamp(0.0, double.infinity),
                top: place(p.rect).center.dy - 10,
                child: _PartName(
                  name: p.name,
                  enabled: widget.enabled,
                  active: p.target == _active,
                ),
              ),
            // 실루엣 조각 (누르는 영역).
            for (final p in _parts)
              Positioned.fromRect(
                key: BodyPartFigure.partKey(p.target),
                rect: place(p.rect),
                child: _buildPart(colors, p),
              ),
            // 확대 프레임 (터치는 아래 조각이 계속 받는다).
            for (final p in popupOrder)
              Positioned.fromRect(
                key: ValueKey('body-popup-${p.target}'),
                rect: place(p.popupRect),
                child: IgnorePointer(child: _buildPopup(colors, p)),
              ),
            // 안내 문구 — 그림 축에 맞춰 가운데 아래.
            Positioned(
              left: 0,
              right: 0,
              bottom: 0,
              child: AnimatedOpacity(
                duration: const Duration(milliseconds: 200),
                opacity: widget.enabled ? 1 : 0,
                child: Text(
                  _active == null ? '부위를 누른 채 좌우로 밀기' : '좌우로 밀어 세기 조절',
                  textAlign: TextAlign.center,
                  style: Theme.of(context)
                      .textTheme
                      .bodySmall
                      ?.copyWith(color: colors.outline),
                ),
              ),
            ),
          ],
        );
      }),
    );
  }

  /// 실루엣 조각 — 누르는 순간 프레임을 띄우고(Listener), 누른 채 가로로 밀면
  /// 세기 조절(GestureDetector). 부위 위의 가로 드래그는 기본/타겟 PageView
  /// 스와이프보다 우선한다.
  Widget _buildPart(ColorScheme colors, _PartSpec p) {
    final level = widget.levelOf(p.target);
    final dimmed = _active != null && p.target != _active;
    final (fill, ink) = _colors(colors, level);
    final on = widget.enabled;
    return Listener(
      onPointerDown: on ? (_) => _press(p.target) : null,
      onPointerUp: (_) => _release(),
      onPointerCancel: (_) => _release(),
      child: GestureDetector(
        behavior: HitTestBehavior.opaque,
        onHorizontalDragStart: on ? (_) {} : null,
        onHorizontalDragUpdate: on ? (d) => _onDragUpdate(p.target, d) : null,
        onHorizontalDragEnd: on ? (_) => _release() : null,
        child: AnimatedOpacity(
          duration: const Duration(milliseconds: 160),
          opacity: dimmed ? 0.35 : 1,
          child: ClipPath(
            clipper: _PathClipper(p.clip),
            child: ColoredBox(
              color: fill,
              child: Align(
                alignment: p.contentAlign,
                child: _LevelText(level: level, color: ink, small: true),
              ),
            ),
          ),
        ),
      ),
    );
  }

  /// 확대 프레임 — 누르고 있는 동안만 보인다. 상체는 팔 없이 몸통만.
  Widget _buildPopup(ColorScheme colors, _PartSpec p) {
    final level = widget.levelOf(p.target);
    final active = p.target == _active;
    final (fill, ink) = _colors(colors, level);
    return AnimatedOpacity(
      duration: Duration(milliseconds: active ? 90 : 140),
      opacity: active ? 1 : 0,
      child: AnimatedScale(
        duration: const Duration(milliseconds: 200),
        curve: active ? Curves.easeOutBack : Curves.easeOutCubic,
        scale: active ? p.zoom : 1,
        child: PhysicalShape(
          clipper: _PathClipper(p.popupClip),
          color: fill,
          elevation: 10,
          shadowColor: colors.shadow,
          child: Align(
            alignment: p.popupAlign,
            child: _buildPicker(level, ink),
          ),
        ),
      ),
    );
  }

  /// 확대 프레임의 내용 — ‹ 2단 › + 단계 점 4개 (화살표는 방향 안내).
  Widget _buildPicker(int level, Color ink) {
    Widget arrow(IconData icon, bool can) =>
        Icon(icon, size: 14, color: ink.withValues(alpha: can ? 1 : 0.3));
    return FittedBox(
      fit: BoxFit.scaleDown,
      child: Column(
        mainAxisSize: MainAxisSize.min,
        children: [
          Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              arrow(Icons.chevron_left, level > 0),
              AnimatedSwitcher(
                duration: const Duration(milliseconds: 150),
                transitionBuilder: (child, anim) {
                  final incoming = child.key == ValueKey(level);
                  final dx = (incoming ? 0.6 : -0.6) * _lastDir;
                  return FadeTransition(
                    opacity: anim,
                    child: SlideTransition(
                      position: Tween(begin: Offset(dx, 0), end: Offset.zero)
                          .animate(anim),
                      child: child,
                    ),
                  );
                },
                child: SizedBox(
                  key: ValueKey(level),
                  width: 30,
                  child: _LevelText(level: level, color: ink, small: false),
                ),
              ),
              arrow(Icons.chevron_right, level < 3),
            ],
          ),
          const SizedBox(height: 3),
          Row(
            mainAxisSize: MainAxisSize.min,
            children: [
              for (var i = 0; i <= 3; i++)
                AnimatedContainer(
                  duration: const Duration(milliseconds: 150),
                  margin: const EdgeInsets.symmetric(horizontal: 1.5),
                  width: i == level ? 8 : 4,
                  height: 4,
                  decoration: BoxDecoration(
                    color: ink.withValues(alpha: i == level ? 1 : 0.4),
                    borderRadius: BorderRadius.circular(2),
                  ),
                ),
            ],
          ),
        ],
      ),
    );
  }
}

class _LevelText extends StatelessWidget {
  const _LevelText(
      {required this.level, required this.color, required this.small});

  final int level;
  final Color color;
  final bool small;

  @override
  Widget build(BuildContext context) {
    final base = small
        ? Theme.of(context).textTheme.labelMedium
        : Theme.of(context).textTheme.labelLarge;
    return Text(
      level == 0 ? '정지' : '$level단',
      textAlign: TextAlign.center,
      style: base?.copyWith(color: color, fontWeight: FontWeight.w700),
    );
  }
}

class _PartName extends StatelessWidget {
  const _PartName(
      {required this.name, required this.enabled, required this.active});

  final String name;
  final bool enabled, active;

  @override
  Widget build(BuildContext context) {
    final colors = Theme.of(context).colorScheme;
    return AnimatedDefaultTextStyle(
      duration: const Duration(milliseconds: 160),
      textAlign: TextAlign.end,
      style: Theme.of(context).textTheme.titleSmall!.copyWith(
            color: !enabled
                ? colors.outline
                : active
                    ? colors.primary
                    : colors.onSurfaceVariant,
            fontWeight: active ? FontWeight.w800 : FontWeight.w500,
          ),
      child: Text(name),
    );
  }
}

class _PathClipper extends CustomClipper<Path> {
  const _PathClipper(this.build);

  final Path Function(Size) build;

  @override
  Path getClip(Size size) => build(size);

  @override
  bool shouldReclip(_PathClipper old) => old.build != build;
}
