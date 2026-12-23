import 'dart:async';
import 'dart:math' as math;

import 'package:dchs_motion_sensors/dchs_motion_sensors.dart';
import 'package:vector_math/vector_math_64.dart';

import '../../../core/math/quaternion_math.dart';
import '../../../src/orientation/sphere_orientation.dart';
import '../../../src/orientation/sphere_orientation_service.dart';

enum ImuFusionSource {
  nativeRotationVector,
  dchsMotionSensors,
}

enum ImuFusionPreference {
  nativeWithDchsFallback,
  dchsMotionSensorsOnly,
}

class ImuOrientationSample {
  const ImuOrientationSample({
    required this.quaternion,
    required this.angularVelocityRadPerSec,
    required this.timestampMs,
    required this.timestampNanos,
    required this.source,
  });

  final Quaternion quaternion;
  final double angularVelocityRadPerSec;
  final int timestampMs;
  final int timestampNanos;
  final ImuFusionSource source;

  double get angularVelocityDegPerSec =>
      angularVelocityRadPerSec * QuaternionMath.radToDeg;

  Vector3 get cameraForward => QuaternionMath.cameraForwardVector(quaternion);
}

class ImuSensorFusionService {
  ImuSensorFusionService({
    SphereOrientationService? nativeOrientationService,
    MotionSensors? sensors,
  }) : _nativeOrientationService =
           nativeOrientationService ?? SphereOrientationService(),
       _sensors = sensors ?? motionSensors;

  final SphereOrientationService _nativeOrientationService;
  final MotionSensors _sensors;

  Stream<ImuOrientationSample> watch({
    ImuFusionPreference preference = ImuFusionPreference.nativeWithDchsFallback,
    Duration samplingPeriod = const Duration(microseconds: 16667),
  }) {
    if (preference == ImuFusionPreference.dchsMotionSensorsOnly) {
      return _watchDchsMotionSensors(samplingPeriod);
    }

    late final StreamController<ImuOrientationSample> controller;
    StreamSubscription<SphereOrientation>? nativeSub;
    StreamSubscription<ImuOrientationSample>? fallbackSub;
    Quaternion? previousNativeQ;
    int? previousNativeNanos;

    void startFallback() {
      if (fallbackSub != null || controller.isClosed) {
        return;
      }
      fallbackSub = _watchDchsMotionSensors(samplingPeriod).listen(
        controller.add,
        onError: controller.addError,
      );
    }

    controller = StreamController<ImuOrientationSample>.broadcast(
      onListen: () {
        nativeSub = _nativeOrientationService.watch().listen(
          (event) {
            final q = QuaternionMath.fromXYZW(
              event.x,
              event.y,
              event.z,
              event.w,
            );
            double velocityRadPerSec;
            if (event.angularVelocityDegreesPerSecond != null) {
              velocityRadPerSec =
                  event.angularVelocityDegreesPerSecond! *
                  QuaternionMath.degToRad;
            } else if (previousNativeQ != null && previousNativeNanos != null) {
              final dtSec =
                  (event.timestampNanos - previousNativeNanos!) / 1e9;
              velocityRadPerSec = QuaternionMath.angularVelocityRadPerSec(
                previousNativeQ!,
                q,
                dtSec,
              );
            } else {
              velocityRadPerSec = 0.0;
            }
            previousNativeQ = q;
            previousNativeNanos = event.timestampNanos;

            controller.add(
              ImuOrientationSample(
                quaternion: q,
                angularVelocityRadPerSec: velocityRadPerSec.isFinite
                    ? velocityRadPerSec
                    : 0.0,
                timestampMs: DateTime.now().millisecondsSinceEpoch,
                timestampNanos: event.timestampNanos,
                source: ImuFusionSource.nativeRotationVector,
              ),
            );
          },
          onError: (Object error, StackTrace stackTrace) {
            nativeSub?.cancel();
            nativeSub = null;
            startFallback();
          },
        );
      },
      onCancel: () async {
        await nativeSub?.cancel();
        await fallbackSub?.cancel();
      },
    );

    return controller.stream;
  }

  Stream<ImuOrientationSample> _watchDchsMotionSensors(
    Duration samplingPeriod,
  ) {
    final intervalMicros = samplingPeriod.inMicroseconds;
    _sensors.absoluteOrientationUpdateInterval = intervalMicros;
    _sensors.gyroscopeUpdateInterval = intervalMicros;
    _sensors.accelerometerUpdateInterval = intervalMicros;
    _sensors.magnetometerUpdateInterval = intervalMicros;

    late final StreamController<ImuOrientationSample> controller;
    StreamSubscription<GyroscopeEvent>? gyroSub;
    StreamSubscription<AbsoluteOrientationEvent>? absSub;
    StreamSubscription<AccelerometerEvent>? accelSub;
    StreamSubscription<MagnetometerEvent>? magSub;

    double latestGyroNormRadPerSec = 0.0;
    final latestAccel = Vector3.zero();
    final latestMag = Vector3.zero();
    var hasAccel = false;
    var hasMag = false;
    Quaternion? previousQ;
    int? previousMicros;

    controller = StreamController<ImuOrientationSample>.broadcast(
      onListen: () {
        gyroSub = _sensors.gyroscope.listen((event) {
          latestGyroNormRadPerSec = math.sqrt(
            event.x * event.x + event.y * event.y + event.z * event.z,
          );
        }, onError: (_) {});

        accelSub = _sensors.accelerometer.listen((event) {
          latestAccel.setValues(event.x, event.y, event.z);
          hasAccel = true;
        }, onError: (_) {});

        magSub = _sensors.magnetometer.listen((event) {
          latestMag.setValues(event.x, event.y, event.z);
          hasMag = true;
        }, onError: (_) {});

        absSub = _sensors.absoluteOrientation.listen(
          (event) {
            final nowMicros = DateTime.now().microsecondsSinceEpoch;
            Quaternion q;
            if (hasAccel && hasMag) {
              final matrix = _sensors.getRotationMatrix(
                latestAccel,
                latestMag,
              );
              q = QuaternionMath.fromRotationMatrix(matrix.getRotation());
            } else {
              q = QuaternionMath.fromEulerRad(
                yawRad: event.yaw,
                pitchRad: event.pitch,
                rollRad: event.roll,
              );
            }

            var angularVelocity = latestGyroNormRadPerSec;
            if (angularVelocity == 0.0 &&
                previousQ != null &&
                previousMicros != null) {
              final dtSec = (nowMicros - previousMicros!) / 1e6;
              final computed = QuaternionMath.angularVelocityRadPerSec(
                previousQ!,
                q,
                dtSec,
              );
              if (computed.isFinite) {
                angularVelocity = computed;
              }
            }
            previousQ = q;
            previousMicros = nowMicros;

            controller.add(
              ImuOrientationSample(
                quaternion: q,
                angularVelocityRadPerSec: angularVelocity,
                timestampMs: nowMicros ~/ 1000,
                timestampNanos: nowMicros * 1000,
                source: ImuFusionSource.dchsMotionSensors,
              ),
            );
          },
          onError: controller.addError,
        );
      },
      onCancel: () async {
        await gyroSub?.cancel();
        await absSub?.cancel();
        await accelSub?.cancel();
        await magSub?.cancel();
      },
    );

    return controller.stream;
  }
}
