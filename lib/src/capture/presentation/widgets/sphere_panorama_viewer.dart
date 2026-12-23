import 'package:flutter/material.dart';
import 'package:panorama_viewer/panorama_viewer.dart';

import '../../../../features/viewer/presentation/equirectangular_panorama_viewer.dart';

class SpherePanoramaViewer extends StatefulWidget {
  const SpherePanoramaViewer({
    required this.image,
    this.maxElevationDegrees = 75,
    this.initialZoom = 1,
    this.maxTextureWidth = EquirectangularPanoramaViewer.defaultMaxTextureWidth,
    this.maxTextureHeight =
        EquirectangularPanoramaViewer.defaultMaxTextureHeight,
    super.key,
  });

  final ImageProvider image;
  final double maxElevationDegrees;
  final double initialZoom;
  final int maxTextureWidth;
  final int maxTextureHeight;

  @override
  State<SpherePanoramaViewer> createState() => _SpherePanoramaViewerState();
}

class _SpherePanoramaViewerState extends State<SpherePanoramaViewer> {
  int _viewerKeyRevision = 0;
  bool _sensorEnabled = false;

  @override
  Widget build(BuildContext context) {
    final safeZoom = widget.initialZoom.clamp(1.0, 3.0).toDouble();
    final safeMaxLat = widget.maxElevationDegrees.clamp(10.0, 90.0).toDouble();

    return Scaffold(
      backgroundColor: Colors.black,
      appBar: AppBar(
        backgroundColor: Colors.black,
        foregroundColor: Colors.white,
        title: const Text('Panorâmica 360°'),
        actions: [
          IconButton(
            tooltip: _sensorEnabled
                ? 'Desativar giroscópio'
                : 'Ativar giroscópio',
            icon: Icon(
              _sensorEnabled
                  ? Icons.screen_rotation_rounded
                  : Icons.touch_app_rounded,
            ),
            onPressed: () => setState(() => _sensorEnabled = !_sensorEnabled),
          ),
          IconButton(
            tooltip: 'Recentrar',
            icon: const Icon(Icons.refresh),
            onPressed: () => setState(() => _viewerKeyRevision++),
          ),
        ],
      ),
      body: Stack(
        fit: StackFit.expand,
        children: [
          EquirectangularPanoramaViewer(
            key: ValueKey(_viewerKeyRevision),
            image: widget.image,
            maxTextureWidth: widget.maxTextureWidth,
            maxTextureHeight: widget.maxTextureHeight,
            initialZoom: safeZoom,
            minZoom: 1.0,
            maxZoom: 3.5,
            minLatitude: -safeMaxLat,
            maxLatitude: safeMaxLat,
            sensorControl: _sensorEnabled
                ? SensorControl.orientation
                : SensorControl.none,
          ),
          const Positioned(
            left: 16,
            right: 16,
            bottom: 16,
            child: IgnorePointer(
              child: Text(
                'Arraste para girar · Pinça para aproximar',
                textAlign: TextAlign.center,
                style: TextStyle(color: Colors.white70),
              ),
            ),
          ),
        ],
      ),
    );
  }
}
