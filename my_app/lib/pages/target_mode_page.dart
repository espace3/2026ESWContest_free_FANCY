import 'package:flutter/material.dart';

import '../services/fan_state_service.dart';
import '../widgets/body_part_figure.dart';
import '../widgets/graphics/recognition_graphic.dart';
import '../widgets/wind_strength_selector.dart';

/// 이동 감지 표시색 — 정상(추적 중)도 오류도 아닌 "잠시 다른 동작 중"이라
/// 테마의 primary/error 대신 주의를 뜻하는 노란색을 쓴다.
const _movingAmber = Color(0xFFB26A00);

/// 객체 추적(타겟) 모드 화면.
///
/// 제안서 3-2 / 4: 객체 인식 성공 여부(Status) 표시, 풍량 선택,
/// 부위 인식 모드 ON 시 머리·상체·하체 부위별 세기 설정을 제공한다 — 사람
/// 모양 그림([BodyPartFigure])의 부위를 눌러 확대한 뒤 좌우로 밀어 조절한다.
/// 값은 [FanStateService]가 소유한다 (영속화 + 변경 즉시 전송 — 리모컨 주체).
///
/// Pixel 6 기준 한 화면(스크롤 없음)에 들어가도록 여백을 촘촘히 잡았다.
///
/// RPi가 보고하는 두 값(ble_protocol.md §3.4)을 여기서 보여준다:
///  - 객체 인식(0x02) → 상단 카드 (왼쪽 문구 + 오른쪽 카메라 뷰 그림).
///  - 유효 모드(0x03) → 부위 모드인데 RPi가 추적으로 내려가 있으면(사용자
///    이동 감지) 안내 배너. 스위치는 켠 채로 두고 상태만 알린다 — 사용자가
///    끈 적이 없고, 다시 정지하면 RPi가 알아서 순찰로 돌아오기 때문.
class TargetModePage extends StatelessWidget {
  const TargetModePage({super.key});

  /// 인식 상태 카드 — recognized가 null이면 "아직 보고 없음"이다
  /// (연결 직후나 추적이 돌기 전). 미인식(false)과 구분해서 보여준다.
  ///
  /// 이동 감지(부위 모드인데 RPi 유효 모드가 추적)는 별도 블록이 아니라 이
  /// 카드에 "인식 중 — 이동 감지"처럼 덧붙이고 노란색으로 표시한다 — 상태가
  /// 한 줄에 모여 읽기 쉽고, 카드가 늘었다 줄었다 하지 않는다.
  Widget _buildStatusCard(BuildContext context, FanStateService fan) {
    final colors = Theme.of(context).colorScheme;
    // 이동 감지는 대상을 인식하고 있을 때만 의미가 있다 ("대상 없음 — 이동
    // 감지" 같은 모순 표시 방지).
    final moving = fan.recognized == true &&
        fan.bodyMode &&
        fan.effectiveMode == 0x02;
    final (icon, title, subtitle, color) = switch (fan.recognized) {
      true => (
          Icons.person,
          '인식 중',
          '대상을 추적하고 있습니다',
          colors.primary,
        ),
      false => (
          Icons.person_off_outlined,
          '대상 없음',
          '카메라에 사람이 보이지 않습니다',
          colors.outline,
        ),
      null => (
          Icons.person_search,
          '인식 대기 중',
          '카메라가 준비되면 표시됩니다',
          colors.outline,
        ),
    };
    final text = Theme.of(context).textTheme;
    // 한 블록: 왼쪽 상태 문구 + 오른쪽 카메라 뷰 그림.
    return Card(
      margin: EdgeInsets.zero,
      color: moving
          ? _movingAmber.withAlpha(0x33)
          : (fan.recognized == true ? colors.primaryContainer : null),
      child: Padding(
        padding: const EdgeInsets.fromLTRB(16, 10, 10, 10),
        child: Row(
          children: [
            Expanded(
              child: Column(
                crossAxisAlignment: CrossAxisAlignment.start,
                mainAxisSize: MainAxisSize.min,
                children: [
                  Row(
                    children: [
                      Icon(moving ? Icons.directions_walk : icon,
                          size: 22, color: moving ? _movingAmber : color),
                      const SizedBox(width: 8),
                      Flexible(
                        child: Text(
                          moving ? '$title — 이동 감지' : title,
                          style: text.titleMedium?.copyWith(
                              color: moving ? _movingAmber : null),
                        ),
                      ),
                    ],
                  ),
                  const SizedBox(height: 6),
                  Text(
                    moving ? '잠시 멈추면 부위별 바람으로 돌아갑니다' : subtitle,
                    style: text.bodyMedium
                        ?.copyWith(color: colors.onSurfaceVariant),
                  ),
                ],
              ),
            ),
            const SizedBox(width: 10),
            RecognitionGraphic(recognized: fan.recognized, moving: moving),
          ],
        ),
      ),
    );
  }

  @override
  Widget build(BuildContext context) {
    final fan = FanStateService.instance;
    final colors = Theme.of(context).colorScheme;
    final text = Theme.of(context).textTheme;
    return ListenableBuilder(
      listenable: fan,
      builder: (context, _) => ListView(
        // 페이지 영역(Pixel 6 약 730dp)에 스크롤 없이 들어가는 배치. 더 작은
        // 화면에서는 넘치는 만큼 스크롤된다.
        padding: const EdgeInsets.fromLTRB(24, 4, 24, 8),
        children: [
          Text('객체 인식 상태', style: text.titleMedium),
          const SizedBox(height: 8),
          _buildStatusCard(context, fan),
          const SizedBox(height: 18),
          Row(
            crossAxisAlignment: CrossAxisAlignment.baseline,
            textBaseline: TextBaseline.alphabetic,
            children: [
              Text('바람 세기', style: text.titleMedium),
              if (fan.bodyMode) ...[
                const SizedBox(width: 8),
                Expanded(
                  child: Text(
                    '부위별 세기가 적용됩니다',
                    textAlign: TextAlign.end,
                    style: text.bodySmall?.copyWith(color: colors.outline),
                  ),
                ),
              ],
            ],
          ),
          const SizedBox(height: 8),
          WindStrengthSelector(
            value: fan.targetStrength,
            onChanged:
                fan.bodyMode ? null : (value) => fan.setTargetStrength(value),
          ),
          const SizedBox(height: 4),
          SwitchListTile(
            contentPadding: const EdgeInsets.symmetric(horizontal: 4),
            title: const Text('부위 인식 모드'),
            subtitle: const Text('부위별 바람 세기 설정'),
            value: fan.bodyMode,
            onChanged: (value) => fan.setBodyMode(value),
          ),
          // 부위 모드가 꺼져 있어도 숨기지 않고 회색 비활성으로 둔다 — 어떤
          // 설정이 있는지 미리 보이고, 켜면 그 값이 그대로 적용된다.
          BodyPartFigure(
            enabled: fan.bodyMode,
            levelOf: fan.bodyStrength,
            onChanged: fan.setBodyStrength,
            height: 340,
          ),
        ],
      ),
    );
  }
}
