import 'dart:io';

import 'package:archive/archive_io.dart';
import 'package:flutter/material.dart';
import 'package:flutter_bloc/flutter_bloc.dart';
import 'package:flutter_test/flutter_test.dart';
import 'package:sphere_360/sphere_360.dart';
import 'package:sphere_360_example/features/gallery/bloc/session_gallery_cubit.dart';
import 'package:sphere_360_example/features/gallery/data/session_export.dart';
import 'package:sphere_360_example/features/gallery/presentation/session_gallery_screen.dart';

void main() {
  late Directory directory;
  setUp(() => directory = Directory.systemTemp.createTempSync('session'));
  tearDown(() => directory.deleteSync(recursive: true));

  SphereStoredSession sessionWith(Map<String, List<int>> files) {
    for (final MapEntry(:key, :value) in files.entries) {
      File('${directory.path}/$key').writeAsBytesSync(value);
    }
    return SphereStoredSession(
      id: '42_abc',
      framePaths: ['${directory.path}/frame_1.jpg'],
      modifiedAt: DateTime(2026),
    );
  }

  test('zips every file of the session unchanged', () async {
    final files = {
      'frame_1.jpg': List.generate(50000, (i) => i * 7 % 256),
      'session.json': '{"id": "42_abc"}'.codeUnits,
      'composition_report.json': '{}'.codeUnits,
    };
    final session = sessionWith(files);
    await exportSession(session);
    final path = await exportSession(session); // Replaces the first one.
    addTearDown(() => File(path).parent.deleteSync(recursive: true));

    expect(path, endsWith('/sphere_session_42_abc.zip'));
    final archive = ZipDecoder().decodeBytes(File(path).readAsBytesSync());
    expect({
      for (final file in archive.files) file.name: file.readBytes(),
    }, files);
  });

  // Run with and without --dart-define=SPHERE_SESSION_EXPORT=true.
  testWidgets('shows the export button only with the flag', (tester) async {
    final session = sessionWith(const {});
    await tester.pumpWidget(
      MaterialApp(
        home: BlocProvider(
          create: (_) => SessionGalleryCubit(
            repository: SphereGalleryRepositoryImpl(
              sessionStore: const SphereSessionStore(),
              panoramaService: SpherePanoramaService(),
            ),
            initialSession: session,
          ),
          child: SessionGalleryScreen(session: session),
        ),
      ),
    );
    expect(
      find.byTooltip('Exportar sessão'),
      sessionExportEnabled ? findsOneWidget : findsNothing,
    );
  });
}
