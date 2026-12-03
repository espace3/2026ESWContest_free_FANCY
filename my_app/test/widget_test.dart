import 'package:flutter/material.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:my_app/app.dart';
import 'package:my_app/pages/basic_mode_page.dart';
import 'package:my_app/pages/target_mode_page.dart';
import 'package:my_app/services/ble/ble_connection_service.dart';
import 'package:my_app/services/ble/ble_protocol.dart' as proto;
import 'package:my_app/services/fan_state_service.dart';
import 'package:my_app/widgets/body_part_figure.dart';
import 'package:my_app/widgets/graphics/graphics_clock.dart';

void main() {
  // 전원 버튼은 BLE 연결 전까지 비활성화되므로, 테스트에서는 실제 BLE 없이
  // "연결됨" 상태를 흉내낸다.
  BleConnectionService.instance.debugMarkConnected();

  // 일러스트는 계속 움직여 pumpAndSettle이 끝나지 않으므로 정지 화면으로 검증.
  GraphicsAnimation.enabled = false;

  // FanStateService는 싱글턴이라 테스트 간 상태가 새지 않게 매번 초기화한다.
  setUp(() {
    FanStateService.instance.debugReset();
    BleConnectionService.instance.debugWrites.clear();
  });

  /// 기본 테스트 화면(800x600)은 가로로 넓고 세로가 짧아, 상단 일러스트 아래
  /// 컨트롤이 화면 밖으로 밀린다 — 실제 대상 기기(Pixel 6, 411x914dp)로 맞춘다.
  void usePhoneScreen(WidgetTester tester) {
    tester.view.physicalSize = const Size(1080, 2400);
    tester.view.devicePixelRatio = 2.625;
    addTearDown(tester.view.reset);
  }

  Future<void> turnOn(WidgetTester tester) async {
    usePhoneScreen(tester);
    await tester.pumpWidget(const EswFanApp());
    await tester.tap(find.byIcon(Icons.power_settings_new));
    await tester.pumpAndSettle();
  }

  testWidgets('전원을 켜면 모드 화면이 나타나고, 다시 누르면 꺼진다', (tester) async {
    usePhoneScreen(tester);
    await tester.pumpWidget(const EswFanApp());

    expect(find.text('전원 버튼을 눌러 시작하세요'), findsOneWidget);

    await tester.tap(find.byIcon(Icons.power_settings_new));
    await tester.pumpAndSettle();

    expect(find.text('기본 모드'), findsOneWidget);
    expect(find.text('전원 버튼을 눌러 시작하세요'), findsNothing);

    // 좌상단으로 이동한 같은 버튼으로 전원 종료.
    await tester.tap(find.byIcon(Icons.power_settings_new));
    await tester.pumpAndSettle();

    expect(find.text('전원 버튼을 눌러 시작하세요'), findsOneWidget);
  });

  testWidgets('모드 화면에서 스와이프하면 타겟 모드로 전환된다', (tester) async {
    await turnOn(tester);

    await tester.fling(find.byType(PageView), const Offset(-400, 0), 1000);
    await tester.pumpAndSettle();

    expect(find.text('객체 인식 상태'), findsOneWidget);
    expect(find.text('타겟 모드'), findsOneWidget);
  });

  testWidgets('부위 인식 모드를 켜면 타겟 모드의 바람 세기가 비활성화된다', (tester) async {
    await turnOn(tester);

    await tester.fling(find.byType(PageView), const Offset(-400, 0), 1000);
    await tester.pumpAndSettle();

    await tester.tap(find.byType(Switch));
    await tester.pumpAndSettle();

    // 공용 세기 선택기는 비활성화, 부위 그림은 활성화.
    // TargetModePage 내부로 범위를 좁혀, 홈 화면 상단의 기본/타겟 전환
    // SegmentedButton과 섞이지 않게 한다.
    final selector = tester.widget<SegmentedButton<int>>(find.descendant(
      of: find.byType(TargetModePage),
      matching: find.byType(SegmentedButton<int>),
    ));
    expect(selector.onSelectionChanged, isNull);
    expect(tester.widget<BodyPartFigure>(find.byType(BodyPartFigure)).enabled,
        isTrue);
    expect(find.text('부위별 세기가 적용됩니다'), findsOneWidget);
  });

  testWidgets('전원 ON과 모드 전환 시 표시값을 재전송한다 (리모컨 주체)', (tester) async {
    final writes = BleConnectionService.instance.debugWrites;
    await turnOn(tester);

    // 전원 ON: power → mode(기본-고정) → 표시 세기 재전송 (ble_protocol.md 3.3).
    expect(writes, [
      [proto.charNoPower, 0x01],
      [proto.charNoMode, 0x00],
      [proto.charNoWind, 0x00, 0x00],
    ]);

    writes.clear();
    await tester.fling(find.byType(PageView), const Offset(-400, 0), 1000);
    await tester.pumpAndSettle();

    // 타겟 모드 전환: mode(0x02) + 타겟 화면의 표시 세기 재전송.
    expect(writes, [
      [proto.charNoMode, 0x02],
      [proto.charNoWind, 0x00, 0x00],
    ]);

    writes.clear();
    await tester.tap(find.byType(Switch));
    await tester.pumpAndSettle();

    // 부위 모드 진입: mode(0x03) + 부위별 세기 3건 (상체 기본 1단).
    expect(writes, [
      [proto.charNoMode, 0x03],
      [proto.charNoWind, 0x01, 0x00],
      [proto.charNoWind, 0x02, 0x01],
      [proto.charNoWind, 0x03, 0x00],
    ]);
  });

  /// 타겟 모드 화면까지 이동 (전원 ON → 오른쪽 페이지로 스와이프).
  Future<void> goToTarget(WidgetTester tester) async {
    await turnOn(tester);
    await tester.fling(find.byType(PageView), const Offset(-400, 0), 1000);
    await tester.pumpAndSettle();
  }

  List<SegmentedButton<int>> targetSelectors(WidgetTester tester) => tester
      .widgetList<SegmentedButton<int>>(find.descendant(
        of: find.byType(TargetModePage),
        matching: find.byType(SegmentedButton<int>),
      ))
      .toList();

  testWidgets('부위 그림은 부위 모드가 꺼져 있어도 보이고 비활성이다', (tester) async {
    await goToTarget(tester);

    expect(find.text('머리'), findsOneWidget);
    expect(find.text('상체'), findsOneWidget);
    expect(find.text('하체'), findsOneWidget);

    final selectors = targetSelectors(tester);
    expect(selectors.length, 1); // 부위는 버튼이 아니라 그림으로 조작
    expect(selectors.first.onSelectionChanged, isNotNull); // 공용은 활성
    expect(tester.widget<BodyPartFigure>(find.byType(BodyPartFigure)).enabled,
        isFalse);

    // 비활성 상태에선 누른 채 밀어도 세기가 바뀌지 않고 전송도 없다.
    final writes = BleConnectionService.instance.debugWrites..clear();
    await tester.drag(
        find.byKey(BodyPartFigure.partKey(0x02)), const Offset(200, 0));
    await tester.pumpAndSettle();
    expect(FanStateService.instance.bodyStrength(0x02), 1);
    expect(writes, isEmpty);
  });

  testWidgets('부위를 누른 채 좌우로 밀면 세기가 바뀌어 전송된다', (tester) async {
    final fan = FanStateService.instance;
    final writes = BleConnectionService.instance.debugWrites;
    await goToTarget(tester);
    await tester.tap(find.byType(Switch));
    await tester.pumpAndSettle();
    writes.clear();

    final upper = find.byKey(BodyPartFigure.partKey(0x02));

    // 누르고 있는 동안만 확대(안내 문구 전환), 떼면 원래대로.
    final press = await tester.startGesture(tester.getCenter(upper));
    await tester.pump();
    expect(find.text('좌우로 밀어 세기 조절'), findsOneWidget);
    await press.up();
    await tester.pumpAndSettle();
    expect(find.text('부위를 누른 채 좌우로 밀기'), findsOneWidget);

    // 왼쪽으로 밀면 약하게 — 상체 기본 1단 → 정지 (0 아래로는 안 내려감).
    // 세 부위 모두 정지인 상태도 유효한 설정이다.
    await tester.drag(upper, const Offset(-120, 0));
    await tester.pumpAndSettle();
    expect(fan.bodyStrength(0x02), 0);
    expect(writes, [
      [proto.charNoWind, 0x02, 0x00],
    ]);

    // 오른쪽으로 길게 밀면 세게 — 3단에서 멈춘다.
    writes.clear();
    await tester.drag(upper, const Offset(200, 0));
    await tester.pumpAndSettle();
    expect(fan.bodyStrength(0x02), 3);
    expect(writes.last, [proto.charNoWind, 0x02, 0x03]);

    // 확대된 부위의 좌우 드래그가 기본/타겟 페이지 스와이프로 새지 않는다.
    expect(fan.page, 1);
  });

  testWidgets('인식 상태 카드가 RPi 보고를 반영한다', (tester) async {
    await goToTarget(tester);
    expect(find.text('인식 대기 중'), findsOneWidget); // 보고 전(null)

    // 실제 notify 경로로 주입 (ble_protocol.md §3.4 타입 0x02).
    FanStateService.instance
        .debugStatusNotify([proto.statusTypeRecognition, 0x01]);
    await tester.pump();
    expect(find.text('인식 중'), findsOneWidget);

    FanStateService.instance
        .debugStatusNotify([proto.statusTypeRecognition, 0x00]);
    await tester.pump();
    expect(find.text('대상 없음'), findsOneWidget);
  });

  testWidgets('부위 모드 중 유효 모드가 추적이면 인식 카드에 이동 감지가 붙는다', (tester) async {
    await goToTarget(tester);
    await tester.tap(find.byType(Switch));
    await tester.pumpAndSettle();
    FanStateService.instance
        .debugStatusNotify([proto.statusTypeRecognition, 0x01]);
    await tester.pump();
    expect(find.text('인식 중'), findsOneWidget);

    // RPi가 이동을 감지해 추적으로 내려감 (유효 모드 push 0x03).
    FanStateService.instance
        .debugStatusNotify([proto.statusTypeEffectiveMode, 0x02]);
    await tester.pump();
    expect(find.text('인식 중 — 이동 감지'), findsOneWidget);

    // 다시 정지해 순찰로 복귀하면 원래 표시로 돌아온다.
    FanStateService.instance
        .debugStatusNotify([proto.statusTypeEffectiveMode, 0x03]);
    await tester.pump();
    expect(find.text('인식 중'), findsOneWidget);
  });

  testWidgets('타겟 모드는 Pixel 6 화면에서 스크롤 없이 한 화면에 들어간다', (tester) async {
    await goToTarget(tester);
    await tester.tap(find.byType(Switch)); // 부위 모드 ON (가장 긴 상태)
    await tester.pumpAndSettle();

    final scrollable = tester.state<ScrollableState>(find.descendant(
      of: find.byType(TargetModePage),
      matching: find.byType(Scrollable),
    ));
    expect(scrollable.position.maxScrollExtent, 0);
  });

  testWidgets('풍량 선택기에 정지 상태가 표시된다', (tester) async {
    await turnOn(tester);

    expect(find.text('정지'), findsOneWidget);
    await tester.tap(find.text('정지'));
    await tester.pump();

    final selector = tester
        .widget<SegmentedButton<int>>(find.descendant(
          of: find.byType(BasicModePage),
          matching: find.byType(SegmentedButton<int>),
        ));
    expect(selector.selected, {0});
  });
}
