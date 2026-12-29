import 'dart:io';
import 'dart:isolate';

import 'package:archive/archive_io.dart';
import 'package:sphere_360/sphere_360.dart';

/// Shows the button that shares a whole capture session, for debugging:
/// `flutter run --dart-define=SPHERE_SESSION_EXPORT=true`.
const sessionExportEnabled = bool.fromEnvironment('SPHERE_SESSION_EXPORT');

/// Zips everything stored for [session]: photos, `session.json`, reports and
/// panorama. Returns the path of the zip, which the next export replaces.
Future<String> exportSession(SphereStoredSession session) {
  final source = File(session.framePaths.firstOrNull ?? session.panoramaPath!)
      .parent
      .path;
  final target = '${Directory.systemTemp.path}/session_export';
  final name = 'sphere_session_${session.id}.zip';
  return Isolate.run(() async {
    final directory = Directory(target);
    // Sessions take tens of MB; keep at most one copy around.
    if (directory.existsSync()) directory.deleteSync(recursive: true);
    directory.createSync(recursive: true);
    // JPEGs do not compress any further.
    await ZipFileEncoder().zipDirectory(
      Directory(source),
      filename: '$target/$name',
      level: ZipFileEncoder.store,
    );
    return '$target/$name';
  });
}
