import 'dart:io';

import 'package:flutter/material.dart';

import '../models/sphere_session_storage_info.dart';
import '../services/sphere_session_store.dart';
import 'widgets/sphere_panorama_viewer.dart';

/// Tela reutilizável de gerenciamento de armazenamento das sessões 360°.
///
/// Exibe o espaço ocupado por cada panorama, seus frames crus e relatórios,
/// permitindo ao usuário:
/// - **Liberar espaço** apagando apenas frames crus e diagnósticos (mantendo
///   o `panorama.jpg` final intacto);
/// - **Apagar toda a sessão** (pasta completa).
///
/// Desacoplada de gerenciadores de estado externos para ser acoplada
/// diretamente em qualquer aplicativo hospedeiro.
class SphereStorageManagementScreen extends StatefulWidget {
  const SphereStorageManagementScreen({
    this.store = const SphereSessionStore(),
    this.title = 'Armazenamento 360°',
    this.onStorageChanged,
    super.key,
  });

  final SphereSessionStore store;
  final String title;
  final VoidCallback? onStorageChanged;

  @override
  State<SphereStorageManagementScreen> createState() =>
      _SphereStorageManagementScreenState();
}

class _SphereStorageManagementScreenState
    extends State<SphereStorageManagementScreen> {
  List<SphereSessionStorageInfo> _sessions = const [];
  bool _loading = true;
  bool _busy = false;
  String? _error;

  @override
  void initState() {
    super.initState();
    _load();
  }

  Future<void> _load() async {
    setState(() {
      _loading = true;
      _error = null;
    });
    try {
      final items = await widget.store.listSessionStorageInfo();
      if (!mounted) return;
      setState(() {
        _sessions = items;
        _loading = false;
      });
    } catch (error) {
      if (!mounted) return;
      setState(() {
        _error = error.toString();
        _loading = false;
      });
    }
  }

  int get _totalBytes =>
      _sessions.fold<int>(0, (sum, item) => sum + item.totalBytes);

  int get _totalPanoramaBytes =>
      _sessions.fold<int>(0, (sum, item) => sum + item.panoramaBytes);

  int get _totalFramesBytes =>
      _sessions.fold<int>(0, (sum, item) => sum + item.framesBytes);

  int get _totalReportsAndOtherBytes => _sessions.fold<int>(
    0,
    (sum, item) => sum + item.reportsBytes + item.otherBytes,
  );

  int get _totalReclaimableBytes =>
      _sessions.fold<int>(0, (sum, item) => sum + item.reclaimableBytes);

  Future<void> _freeRawFrames(SphereSessionStorageInfo session) async {
    if (_busy || session.reclaimableBytes <= 0) return;
    final reclaimableLabel = SphereSessionStorageInfo.formatBytes(
      session.reclaimableBytes,
    );
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('Liberar espaço desta sessão?'),
        content: Text(
          'Os ${session.frameCount} frames crus e relatórios serão removidos '
          '($reclaimableLabel liberados).\n\n'
          'O panorama final (panorama.jpg) será preservado, mas não será '
          'possível regerar o panorama a partir desta captura.',
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(context, false),
            child: const Text('Cancelar'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(context, true),
            child: const Text('Liberar espaço'),
          ),
        ],
      ),
    );
    if (confirmed != true || !mounted) return;

    setState(() => _busy = true);
    try {
      final freed = await widget.store.deleteRawFrames(session.sessionId);
      widget.onStorageChanged?.call();
      await _load();
      if (!mounted) return;
      ScaffoldMessenger.of(context).showSnackBar(
        SnackBar(
          content: Text(
            '${SphereSessionStorageInfo.formatBytes(freed)} liberados. '
            'Panorama preservado.',
          ),
        ),
      );
    } finally {
      if (mounted) setState(() => _busy = false);
    }
  }

  Future<void> _freeAllRawFrames() async {
    final totalReclaimable = _totalReclaimableBytes;
    if (_busy || totalReclaimable <= 0) return;
    final eligible = _sessions.where((s) => s.reclaimableBytes > 0).toList();
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('Liberar todos os frames crus?'),
        content: Text(
          'Serão removidos os frames crus e relatórios de ${eligible.length} '
          'sessão(ões) com panorama pronto, liberando '
          '${SphereSessionStorageInfo.formatBytes(totalReclaimable)}.\n\n'
          'Todos os panoramas finais (panorama.jpg) serão mantidos.',
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(context, false),
            child: const Text('Cancelar'),
          ),
          FilledButton(
            onPressed: () => Navigator.pop(context, true),
            child: const Text('Liberar tudo'),
          ),
        ],
      ),
    );
    if (confirmed != true || !mounted) return;

    setState(() => _busy = true);
    try {
      var totalFreed = 0;
      for (final session in eligible) {
        totalFreed += await widget.store.deleteRawFrames(session.sessionId);
      }
      widget.onStorageChanged?.call();
      await _load();
      if (!mounted) return;
      ScaffoldMessenger.of(context).showSnackBar(
        SnackBar(
          content: Text(
            '${SphereSessionStorageInfo.formatBytes(totalFreed)} liberados '
            'mantendo todos os panoramas.',
          ),
        ),
      );
    } finally {
      if (mounted) setState(() => _busy = false);
    }
  }

  Future<void> _deleteSession(SphereSessionStorageInfo session) async {
    if (_busy) return;
    final totalLabel = SphereSessionStorageInfo.formatBytes(session.totalBytes);
    final confirmed = await showDialog<bool>(
      context: context,
      builder: (context) => AlertDialog(
        title: const Text('Apagar pasta completa?'),
        content: Text(
          'Todos os arquivos desta sessão ($totalLabel), incluindo o panorama '
          'final, frames e relatórios, serão apagados permanentemente.',
        ),
        actions: [
          TextButton(
            onPressed: () => Navigator.pop(context, false),
            child: const Text('Cancelar'),
          ),
          FilledButton.tonal(
            onPressed: () => Navigator.pop(context, true),
            child: const Text('Apagar tudo'),
          ),
        ],
      ),
    );
    if (confirmed != true || !mounted) return;

    setState(() => _busy = true);
    try {
      await widget.store.deleteSession(session.sessionId);
      widget.onStorageChanged?.call();
      await _load();
      if (!mounted) return;
      ScaffoldMessenger.of(context).showSnackBar(
        SnackBar(content: Text('Sessão removida ($totalLabel liberados).')),
      );
    } finally {
      if (mounted) setState(() => _busy = false);
    }
  }

  void _openPanorama(SphereSessionStorageInfo session) {
    final path = session.panoramaPath;
    if (path == null) return;
    Navigator.of(context).push(
      MaterialPageRoute<void>(
        builder: (_) => SpherePanoramaViewer(
          image: FileImage(File(path)),
          maxElevationDegrees: session.isHorizontalPanorama ? 18 : 82,
          initialZoom: session.isHorizontalPanorama ? 1.8 : 1,
        ),
      ),
    );
  }

  String _formatDate(DateTime date) {
    final local = date.toLocal();
    String pad(int value) => value.toString().padLeft(2, '0');
    return '${pad(local.day)}/${pad(local.month)}/${local.year} '
        '${pad(local.hour)}:${pad(local.minute)}';
  }

  @override
  Widget build(BuildContext context) {
    final theme = Theme.of(context);
    return Scaffold(
      appBar: AppBar(
        title: Text(widget.title),
        actions: [
          IconButton(
            tooltip: 'Atualizar',
            onPressed: _busy ? null : _load,
            icon: const Icon(Icons.refresh_rounded),
          ),
        ],
      ),
      body: _loading
          ? const Center(child: CircularProgressIndicator())
          : _error != null
          ? Center(
              child: Padding(
                padding: const EdgeInsets.all(24),
                child: Text('Erro ao ler armazenamento: $_error'),
              ),
            )
          : _sessions.isEmpty
          ? const Center(
              child: Padding(
                padding: EdgeInsets.all(24),
                child: Text('Nenhuma sessão panorâmica armazenada.'),
              ),
            )
          : RefreshIndicator(
              onRefresh: _load,
              child: ListView.builder(
                padding: const EdgeInsets.fromLTRB(16, 12, 16, 24),
                itemCount: _sessions.length + 1,
                itemBuilder: (context, index) {
                  if (index == 0) {
                    return _buildSummaryCard(theme);
                  }
                  return _buildSessionCard(theme, _sessions[index - 1]);
                },
              ),
            ),
    );
  }

  Widget _buildSummaryCard(ThemeData theme) {
    final total = _totalBytes;
    final panoRatio = total == 0 ? 0.0 : _totalPanoramaBytes / total;
    final framesRatio = total == 0 ? 0.0 : _totalFramesBytes / total;
    final otherRatio = total == 0 ? 0.0 : _totalReportsAndOtherBytes / total;
    final reclaimable = _totalReclaimableBytes;

    return Card(
      margin: const EdgeInsets.only(bottom: 16),
      child: Padding(
        padding: const EdgeInsets.all(16),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Row(
              mainAxisAlignment: MainAxisAlignment.spaceBetween,
              children: [
                Text(
                  'Uso total (${_sessions.length} sessões)',
                  style: theme.textTheme.titleMedium?.copyWith(
                    fontWeight: FontWeight.w700,
                  ),
                ),
                Text(
                  SphereSessionStorageInfo.formatBytes(total),
                  style: theme.textTheme.titleLarge?.copyWith(
                    fontWeight: FontWeight.w800,
                    color: theme.colorScheme.primary,
                  ),
                ),
              ],
            ),
            const SizedBox(height: 12),
            ClipRRect(
              borderRadius: BorderRadius.circular(6),
              child: SizedBox(
                height: 10,
                child: Row(
                  children: [
                    if (panoRatio > 0)
                      Expanded(
                        flex: (panoRatio * 1000).round().clamp(1, 1000),
                        child: Container(color: theme.colorScheme.primary),
                      ),
                    if (framesRatio > 0)
                      Expanded(
                        flex: (framesRatio * 1000).round().clamp(1, 1000),
                        child: Container(color: theme.colorScheme.tertiary),
                      ),
                    if (otherRatio > 0)
                      Expanded(
                        flex: (otherRatio * 1000).round().clamp(1, 1000),
                        child: Container(
                          color: theme.colorScheme.outlineVariant,
                        ),
                      ),
                  ],
                ),
              ),
            ),
            const SizedBox(height: 12),
            Wrap(
              spacing: 16,
              runSpacing: 6,
              children: [
                _LegendDot(
                  color: theme.colorScheme.primary,
                  label:
                      'Panoramas: ${SphereSessionStorageInfo.formatBytes(_totalPanoramaBytes)}',
                ),
                _LegendDot(
                  color: theme.colorScheme.tertiary,
                  label:
                      'Frames crus: ${SphereSessionStorageInfo.formatBytes(_totalFramesBytes)}',
                ),
                _LegendDot(
                  color: theme.colorScheme.outlineVariant,
                  label:
                      'Relatórios/outros: ${SphereSessionStorageInfo.formatBytes(_totalReportsAndOtherBytes)}',
                ),
              ],
            ),
            if (reclaimable > 0) ...[
              const SizedBox(height: 14),
              SizedBox(
                width: double.infinity,
                child: FilledButton.icon(
                  onPressed: _busy ? null : _freeAllRawFrames,
                  icon: const Icon(Icons.cleaning_services_outlined),
                  label: Text(
                    'Liberar ${SphereSessionStorageInfo.formatBytes(reclaimable)} '
                    'em frames crus',
                  ),
                ),
              ),
            ],
          ],
        ),
      ),
    );
  }

  Widget _buildSessionCard(
    ThemeData theme,
    SphereSessionStorageInfo session,
  ) {
    final date = session.createdAt ?? session.modifiedAt;
    final thumb = session.thumbnailPath;

    return Card(
      margin: const EdgeInsets.only(bottom: 12),
      clipBehavior: Clip.antiAlias,
      child: Padding(
        padding: const EdgeInsets.all(12),
        child: Column(
          crossAxisAlignment: CrossAxisAlignment.start,
          children: [
            Row(
              crossAxisAlignment: CrossAxisAlignment.start,
              children: [
                GestureDetector(
                  onTap: session.hasPanorama
                      ? () => _openPanorama(session)
                      : null,
                  child: ClipRRect(
                    borderRadius: BorderRadius.circular(8),
                    child: SizedBox(
                      width: 84,
                      height: 56,
                      child: thumb != null
                          ? Image.file(
                              File(thumb),
                              fit: BoxFit.cover,
                              cacheWidth: 256,
                            )
                          : Container(
                              color: theme.colorScheme.surfaceContainerHighest,
                              child: const Icon(Icons.panorama_outlined),
                            ),
                    ),
                  ),
                ),
                const SizedBox(width: 12),
                Expanded(
                  child: Column(
                    crossAxisAlignment: CrossAxisAlignment.start,
                    children: [
                      Text(
                        _formatDate(date),
                        style: theme.textTheme.titleSmall?.copyWith(
                          fontWeight: FontWeight.w700,
                        ),
                      ),
                      const SizedBox(height: 2),
                      Text(
                        'Total: ${SphereSessionStorageInfo.formatBytes(session.totalBytes)}',
                        style: theme.textTheme.bodyMedium?.copyWith(
                          color: theme.colorScheme.primary,
                          fontWeight: FontWeight.w600,
                        ),
                      ),
                      const SizedBox(height: 4),
                      Text(
                        'Panorama: ${session.hasPanorama ? SphereSessionStorageInfo.formatBytes(session.panoramaBytes) : 'não gerado'} · '
                        'Frames (${session.frameCount}): ${SphereSessionStorageInfo.formatBytes(session.framesBytes)} · '
                        'Relatórios (${session.reportCount}): ${SphereSessionStorageInfo.formatBytes(session.reportsBytes)}',
                        style: theme.textTheme.bodySmall,
                      ),
                    ],
                  ),
                ),
              ],
            ),
            const SizedBox(height: 8),
            ExpansionTile(
              tilePadding: EdgeInsets.zero,
              childrenPadding: const EdgeInsets.only(bottom: 8),
              title: Text(
                'Ver arquivos (${session.files.length})',
                style: theme.textTheme.labelLarge,
              ),
              children: [
                for (final file in session.files)
                  ListTile(
                    dense: true,
                    visualDensity: VisualDensity.compact,
                    contentPadding: EdgeInsets.zero,
                    leading: Icon(
                      switch (file.category) {
                        SphereStorageFileCategory.panorama =>
                          Icons.panorama_rounded,
                        SphereStorageFileCategory.frame =>
                          Icons.photo_outlined,
                        SphereStorageFileCategory.report =>
                          Icons.description_outlined,
                        SphereStorageFileCategory.other =>
                          Icons.folder_outlined,
                      },
                      size: 18,
                    ),
                    title: Text(
                      file.name,
                      overflow: TextOverflow.ellipsis,
                      style: theme.textTheme.bodySmall,
                    ),
                    trailing: Text(
                      SphereSessionStorageInfo.formatBytes(file.bytes),
                      style: theme.textTheme.bodySmall?.copyWith(
                        fontWeight: FontWeight.w600,
                      ),
                    ),
                  ),
              ],
            ),
            Row(
              children: [
                if (session.hasPanorama && session.reclaimableBytes > 0)
                  Expanded(
                    child: OutlinedButton.icon(
                      onPressed: _busy ? null : () => _freeRawFrames(session),
                      icon: const Icon(
                        Icons.cleaning_services_outlined,
                        size: 18,
                      ),
                      label: Text(
                        'Limpar frames (${SphereSessionStorageInfo.formatBytes(session.reclaimableBytes)})',
                        overflow: TextOverflow.ellipsis,
                      ),
                    ),
                  ),
                if (session.hasPanorama && session.reclaimableBytes > 0)
                  const SizedBox(width: 8),
                Expanded(
                  child: FilledButton.tonalIcon(
                    onPressed: _busy ? null : () => _deleteSession(session),
                    icon: const Icon(Icons.delete_outline, size: 18),
                    label: const Text('Apagar pasta'),
                  ),
                ),
              ],
            ),
          ],
        ),
      ),
    );
  }
}

class _LegendDot extends StatelessWidget {
  const _LegendDot({required this.color, required this.label});

  final Color color;
  final String label;

  @override
  Widget build(BuildContext context) {
    return Row(
      mainAxisSize: MainAxisSize.min,
      children: [
        Container(
          width: 10,
          height: 10,
          decoration: BoxDecoration(color: color, shape: BoxShape.circle),
        ),
        const SizedBox(width: 6),
        Text(label, style: Theme.of(context).textTheme.bodySmall),
      ],
    );
  }
}
