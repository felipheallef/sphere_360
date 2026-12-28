import 'dart:developer' as developer;

/// Níveis de severidade emitidos pelo plugin `sphere_360`.
enum SphereLogLevel {
  debug,
  info,
  warning,
  error,
}

/// Callback plugável para aplicativos hospedeiros redirecionarem os logs do
/// plugin para Talker, Sentry, Crashlytics ou logger corporativo próprio.
typedef SphereLogHandler = void Function(
  SphereLogLevel level,
  String message, {
  String? tag,
  Object? error,
  StackTrace? stackTrace,
});

/// Logger desacoplado e sem dependências externas do plugin `sphere_360`.
///
/// Por padrão escreve via `dart:developer.log`. Apps hospedeiros podem conectar
/// seu próprio logger chamando [SphereLogger.configure].
class SphereLogger {
  SphereLogger._();

  static SphereLogHandler? _handler;

  /// Registra um callback customizado de log (ou `null` para restaurar o padrão).
  static void configure(SphereLogHandler? handler) {
    _handler = handler;
  }

  static void _emit(
    SphereLogLevel level,
    String message, {
    String? tag,
    Object? error,
    StackTrace? stackTrace,
  }) {
    final handler = _handler;
    if (handler != null) {
      handler(level, message, tag: tag, error: error, stackTrace: stackTrace);
      return;
    }
    final prefix = (tag == null || tag.isEmpty) ? 'Sphere360' : 'Sphere360.$tag';
    final devLevel = switch (level) {
      SphereLogLevel.debug => 500,
      SphereLogLevel.info => 800,
      SphereLogLevel.warning => 900,
      SphereLogLevel.error => 1000,
    };
    developer.log(
      message,
      name: prefix,
      level: devLevel,
      error: error,
      stackTrace: stackTrace,
    );
  }

  static void debug(String message, {String? tag}) {
    _emit(SphereLogLevel.debug, message, tag: tag);
  }

  static void info(String message, {String? tag}) {
    _emit(SphereLogLevel.info, message, tag: tag);
  }

  static void warning(String message, {String? tag}) {
    _emit(SphereLogLevel.warning, message, tag: tag);
  }

  static void error(
    String message, {
    Object? error,
    StackTrace? stackTrace,
    String? tag,
  }) {
    _emit(
      SphereLogLevel.error,
      message,
      tag: tag,
      error: error,
      stackTrace: stackTrace,
    );
  }

  static void handle(
    Object exception, [
    StackTrace? stackTrace,
    String? message,
    String? tag,
  ]) {
    _emit(
      SphereLogLevel.error,
      message ?? exception.toString(),
      tag: tag,
      error: exception,
      stackTrace: stackTrace,
    );
  }
}
