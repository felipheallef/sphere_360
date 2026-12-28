import 'dart:io';

import 'package:flutter_test/flutter_test.dart';
import 'package:sphere_360/sphere_360.dart';

void main() {
  late Directory root;
  late Directory documents;
  late Directory temporary;

  setUp(() async {
    root = await Directory.systemTemp.createTemp('sphere_360_store_test_');
    documents = Directory('${root.path}/documents');
    temporary = Directory('${root.path}/temporary');
    await documents.create(recursive: true);
    await temporary.create(recursive: true);
  });

  tearDown(() async {
    if (await root.exists()) await root.delete(recursive: true);
  });

  SphereSessionStore store() {
    return SphereSessionStore(
      documentsDirectoryProvider: () async => documents,
      temporaryDirectoryProvider: () async => temporary,
    );
  }

  Future<SphereCaptureSession> createSession(
    SphereSessionStore sessionStore,
    String id,
  ) async {
    final directory = await sessionStore.sessionDirectory(id);
    final path = '${directory.path}/frame_1.jpg';
    await File(path).writeAsBytes(const [0xff, 0xd8, 0xff]);
    final session = SphereCaptureSession(
      id: id,
      frames: [
        SphereCapturedFrame(path: path, capturedAt: DateTime(2026, 1, 1)),
      ],
    );
    await sessionStore.saveSession(session);
    return session;
  }

  test('duas sessões independentes permanecem na listagem', () async {
    final first = store();
    final firstSession = await createSession(first, 'first');
    final secondSession = await createSession(first, 'second');

    final sessions = await store().listSessions();

    expect(
      sessions.map((session) => session.id),
      containsAll(['first', 'second']),
    );
    expect(firstSession.id, isNot(secondSession.id));
    expect(sessions, hasLength(2));
  });

  test('IDs gerados são diferentes mesmo em chamadas consecutivas', () {
    final ids = {
      SphereSessionStore.generateSessionId(),
      SphereSessionStore.generateSessionId(),
      SphereSessionStore.generateSessionId(),
    };

    expect(ids, hasLength(3));
  });

  test('saídas BLEND e MAX não são contadas como frames da galeria', () async {
    final sessionStore = store();
    final directory = await sessionStore.sessionDirectory('derived_outputs');
    await File('${directory.path}/frame_1.jpg').writeAsBytes(const [1]);
    await File('${directory.path}/panorama.jpg').writeAsBytes(const [1]);
    await File('${directory.path}/panorama_blend.jpg').writeAsBytes(const [1]);
    await File('${directory.path}/panorama_max.jpg').writeAsBytes(const [1]);

    final sessions = await sessionStore.listSessions();

    expect(sessions.single.frameCount, 1);
    expect(sessions.single.panoramaPath, endsWith('/panorama.jpg'));
  });

  test('uma sessão não sobrescreve a outra após recriar o serviço', () async {
    final firstStore = store();
    await createSession(firstStore, 'session_a');
    await createSession(firstStore, 'session_b');

    final recreatedStore = store();
    final sessions = await recreatedStore.listSessions();

    expect(
      sessions.map((session) => session.id),
      containsAll(['session_a', 'session_b']),
    );
    expect(sessions.every((session) => session.frameCount == 1), isTrue);
  });

  test('remove somente a sessão solicitada', () async {
    final sessionStore = store();
    await createSession(sessionStore, 'keep');
    await createSession(sessionStore, 'remove');

    await sessionStore.deleteSession('remove');

    final sessions = await store().listSessions();
    expect(sessions.map((session) => session.id), ['keep']);
    expect(
      await Directory('${documents.path}/sphere_360/sessions/remove').exists(),
      isFalse,
    );
  });

  test(
    'recupera sessão incompleta e sessão antiga no diretório temporário',
    () async {
      final sessionStore = store();
      final incomplete = await createSession(sessionStore, 'incomplete');

      final legacyDirectory = Directory(
        '${temporary.path}/sphere_360/sessions/legacy',
      );
      await legacyDirectory.create(recursive: true);
      await File('${legacyDirectory.path}/frame_1.jpg')
          .writeAsBytes(const [0xff, 0xd8, 0xff]);

      final sessions = await store().listSessions();

      expect(sessions.map((session) => session.id), contains(incomplete.id));
      expect(sessions.map((session) => session.id), contains('legacy'));
    },
  );

  test('persiste e recupera quaternion e FOV da sessão', () async {
    final sessionStore = store();
    final directory = await sessionStore.sessionDirectory('with_metadata');
    final path = '${directory.path}/frame_1.jpg';
    await File(path).writeAsBytes(const [0xff, 0xd8, 0xff]);
    await sessionStore.saveSession(
      SphereCaptureSession(
        id: 'with_metadata',
        horizontalFov: 79.10,
        verticalFov: 95.51,
        sensorOrientation: 90,
        cameraId: '3',
        capturePlanId: 'compact13',
        frames: [
          SphereCapturedFrame(
            path: path,
            capturedAt: DateTime(2026, 1, 1),
            orientation: const SphereOrientation(
              w: 1,
              x: 0,
              y: 0,
              z: 0,
              timestampNanos: 123,
            ),
          ),
        ],
      ),
    );

    final loaded = await store().loadSession('with_metadata');

    expect(loaded, isNotNull);
    expect(loaded!.horizontalFov, 79.10);
    expect(loaded.verticalFov, 95.51);
    expect(loaded.frames.single.orientation!.w, 1);
    expect(loaded.frames.single.orientation!.timestampNanos, 123);
    expect(loaded.capturePlanId, 'compact13');

    final poseMetadata = await store().loadSessionMetadata('with_metadata');
    expect(poseMetadata, isNotNull);
    expect(poseMetadata!.frames, hasLength(1));
    expect(poseMetadata.frames.single.filePath, path);
    expect(poseMetadata.frames.single.quaternion.w, closeTo(1.0, 1e-6));
    expect(poseMetadata.frames.single.fov.horizontalDeg, 79.10);
    expect(poseMetadata.frames.single.fov.verticalDeg, 95.51);
  });

  test(
    'deleteGeneratedPanoramas remove panoramas antigos e preserva frames',
    () async {
      final sessionStore = store();
      await createSession(sessionStore, 'regen');
      final directory = await sessionStore.sessionDirectory('regen');

      final frame = File('${directory.path}/frame_1.jpg');
      final panorama = File('${directory.path}/panorama.jpg');
      final enhanced = File('${directory.path}/panorama_ai.jpg');
      final report = File('${directory.path}/panorama_ai_report.json');
      final postDir = Directory('${directory.path}/post_processing');

      await panorama.writeAsBytes(const [1, 2, 3]);
      await enhanced.writeAsBytes(const [4, 5, 6]);
      await report.writeAsString('{"ok": true}');
      await postDir.create(recursive: true);
      await File('${postDir.path}/stage.jpg').writeAsBytes(const [7, 8]);

      await sessionStore.deleteGeneratedPanoramas('regen');

      expect(await frame.exists(), isTrue);
      expect(await panorama.exists(), isFalse);
      expect(await enhanced.exists(), isFalse);
      expect(await report.exists(), isFalse);
      expect(await postDir.exists(), isFalse);
    },
  );

  test(
    'storage info detalha tamanhos e deleteRawFrames preserva panorama.jpg',
    () async {
      final sessionStore = store();
      await createSession(sessionStore, 'storage_case');
      final directory = await sessionStore.sessionDirectory('storage_case');

      final frame1 = File('${directory.path}/frame_1.jpg');
      final frame2 = File('${directory.path}/frame_2.jpg');
      final panorama = File('${directory.path}/panorama.jpg');
      final report = File('${directory.path}/composition_report.json');

      await frame1.writeAsBytes(List<int>.filled(1000, 1));
      await frame2.writeAsBytes(List<int>.filled(2000, 2));
      await panorama.writeAsBytes(List<int>.filled(500, 3));
      await report.writeAsString('{"width":4096}');

      final info = await sessionStore.getSessionStorageInfo('storage_case');
      expect(info, isNotNull);
      expect(info!.panoramaBytes, 500);
      expect(info.framesBytes, 3000);
      expect(info.frameCount, 2);
      expect(info.hasPanorama, isTrue);
      expect(info.reclaimableBytes, 3000 + await report.length());

      final freed = await sessionStore.deleteRawFrames('storage_case');
      expect(freed, info.reclaimableBytes);
      expect(await panorama.exists(), isTrue);
      expect(
        await File('${directory.path}/session_metadata.json').exists(),
        isTrue,
      );
      expect(await frame1.exists(), isFalse);
      expect(await frame2.exists(), isFalse);
      expect(await report.exists(), isFalse);

      // A sessão deve continuar visível na galeria mesmo sem frames crus.
      final listed = await sessionStore.listSessions();
      expect(listed.length, 1);
      expect(listed.single.id, 'storage_case');
      expect(listed.single.panoramaPath, panorama.path);
      expect(listed.single.frameCount, 0);
    },
  );
}
