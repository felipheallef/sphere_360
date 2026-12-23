import 'package:flutter/widgets.dart';
import 'package:panorama_viewer/panorama_viewer.dart';

class EquirectangularPanoramaViewer extends StatefulWidget {
  const EquirectangularPanoramaViewer({
    required this.image,
    this.maxTextureWidth = defaultMaxTextureWidth,
    this.maxTextureHeight = defaultMaxTextureHeight,
    this.initialZoom = 1.0,
    this.minZoom = 1.0,
    this.maxZoom = 3.5,
    this.minLatitude = -90.0,
    this.maxLatitude = 90.0,
    this.sensorControl = SensorControl.none,
    this.interactive = true,
    this.sensitivity = 1.0,
    this.onViewChanged,
    super.key,
  });

  static const int defaultMaxTextureWidth = 2048;
  static const int defaultMaxTextureHeight = 1024;

  final ImageProvider image;
  final int maxTextureWidth;
  final int maxTextureHeight;
  final double initialZoom;
  final double minZoom;
  final double maxZoom;
  final double minLatitude;
  final double maxLatitude;
  final SensorControl sensorControl;
  final bool interactive;
  final double sensitivity;
  final void Function(double longitude, double latitude, double tilt)?
  onViewChanged;

  static ImageProvider capTextureProvider(
    ImageProvider provider, {
    int maxWidth = defaultMaxTextureWidth,
    int maxHeight = defaultMaxTextureHeight,
  }) {
    return ResizeImage.resizeIfNeeded(maxWidth, maxHeight, provider);
  }

  @override
  State<EquirectangularPanoramaViewer> createState() =>
      _EquirectangularPanoramaViewerState();
}

class _EquirectangularPanoramaViewerState
    extends State<EquirectangularPanoramaViewer> {
  late ImageProvider _cappedProvider;

  @override
  void initState() {
    super.initState();
    _cappedProvider = _buildCappedProvider();
  }

  @override
  void didUpdateWidget(covariant EquirectangularPanoramaViewer oldWidget) {
    super.didUpdateWidget(oldWidget);
    if (oldWidget.image != widget.image ||
        oldWidget.maxTextureWidth != widget.maxTextureWidth ||
        oldWidget.maxTextureHeight != widget.maxTextureHeight) {
      _cappedProvider = _buildCappedProvider();
    }
  }

  ImageProvider _buildCappedProvider() {
    return EquirectangularPanoramaViewer.capTextureProvider(
      widget.image,
      maxWidth: widget.maxTextureWidth,
      maxHeight: widget.maxTextureHeight,
    );
  }

  @override
  Widget build(BuildContext context) {
    final safeMinZoom = widget.minZoom.clamp(0.5, 5.0);
    final safeMaxZoom = widget.maxZoom.clamp(safeMinZoom, 5.0);
    final safeInitialZoom = widget.initialZoom.clamp(safeMinZoom, safeMaxZoom);

    return PanoramaViewer(
      zoom: safeInitialZoom,
      minZoom: safeMinZoom,
      maxZoom: safeMaxZoom,
      minLatitude: widget.minLatitude.clamp(-90.0, 90.0),
      maxLatitude: widget.maxLatitude.clamp(-90.0, 90.0),
      interactive: widget.interactive,
      sensitivity: widget.sensitivity,
      sensorControl: widget.sensorControl,
      onViewChanged: widget.onViewChanged,
      child: Image(
        image: _cappedProvider,
        fit: BoxFit.fill,
        filterQuality: FilterQuality.medium,
        gaplessPlayback: true,
      ),
    );
  }
}
