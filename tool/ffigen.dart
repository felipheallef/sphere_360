import 'dart:io';

import 'package:ffigen/ffigen.dart';

/// Regenerates the bindings of the C++ core: `dart run tool/ffigen.dart`.
Future<void> main() async {
  final packageRoot = Platform.script.resolve('../');
  final header = packageRoot.resolve('src/include/sphere_core.h');
  await FfiGenerator(
    input: Input(
      entryPoints: [header],
      include: (path) => path.pathSegments.last == 'sphere_core.h',
    ),
    output: Output(
      dart: DartOutput(
        path: packageRoot.resolve('lib/src/native/sphere_core_bindings.g.dart'),
      ),
      preamble: '// ignore_for_file: type=lint, unused_import',
    ),
    visitors: [
      Visitor(
        func: (node) => node.isIncluded = node.name.startsWith('sphere_'),
        struct: (node) => node.isIncluded = node.name.startsWith('Sphere'),
      ),
    ],
  ).generate();
}
