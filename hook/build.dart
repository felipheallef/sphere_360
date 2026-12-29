import 'package:code_assets/code_assets.dart';
import 'package:hooks/hooks.dart';
import 'package:native_toolchain_cmake/native_toolchain_cmake.dart';

/// Asset id expected by the generated `@Native` bindings:
/// `package:sphere_360/src/native/sphere_core_bindings.g.dart`.
const _assetName = 'src/native/sphere_core_bindings.g.dart';

/// Builds the C++ core in `src/` for the platform being compiled.
void main(List<String> args) async {
  await build(args, (input, output) async {
    if (!input.config.buildCodeAssets) return;

    final installDirectory = input.outputDirectory.resolve('install/');
    await CMakeBuilder.create(
      name: 'sphere_core',
      sourceDir: input.packageRoot.resolve('src/'),
      defines: {'CMAKE_INSTALL_PREFIX': installDirectory.toFilePath()},
      targets: ['install'],
    ).run(input: input, output: output);

    final libraryName = input.config.code.targetOS.dylibFileName('sphere_core');
    output.assets.code.add(
      CodeAsset(
        package: input.packageName,
        name: _assetName,
        linkMode: DynamicLoadingBundled(),
        file: installDirectory.resolve('lib/$libraryName'),
      ),
    );
    output.dependencies.addAll([
      for (final path in [
        'CMakeLists.txt',
        'include/sphere_core.h',
        'sphere_core.cpp',
        'sphere_image.cpp',
        'sphere_internal.h',
        'sphere_stitch.cpp',
        'third_party/stb_image.h',
        'third_party/stb_image_write.h',
      ])
        input.packageRoot.resolve('src/$path'),
    ]);
  });
}
