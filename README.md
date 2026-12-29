# Sphere360 — Plugin Flutter de Captura Espacial 360° e Stitching Nativo 4K (C++17 Zero-OpenCV)

Plugin **Flutter** para captura guiada em **360° × 180°** com sensores IMU, preview esférico incremental em GPU, costura (*stitching*) nativa **4K (`4096×2048`)** em **C++17 compartilhado** (uma única biblioteca para Android e iOS via *build hook* e `dart:ffi`, **sem OpenCV**), visualizador 360° em `FragmentShader` e gerenciamento completo de armazenamento de sessões.

O plugin também inclui um pipeline modular em **Dart / `Isolate`** (`lib/core/` e `lib/features/`) para captura por grade esférica, costura local/remota 2K (`2048×1024`), extração/reintegração retilínea para backends externos de edição por IA e visualização alternativa via `panorama_viewer`.

## Destaques da Arquitetura

* **Núcleo Nativo C++17 Zero-OpenCV (`sphere_core`):** o mesmo código em **Android e iOS**, compilado por `hook/build.dart` (`native_toolchain_cmake`) e chamado por bindings `@Native` gerados com `ffigen`, com binário de ~240 KB no iOS e ~400 KB no Android arm64 (substituindo o AAR OpenCV de ~15–55 MB).
* **Pipeline Fotogramétrico 4K GPano:** extração **FAST-9 + Harris + rBRIEF**, **2-Point TRIAD RANSAC em SO(3)**, **Joint Bundle Adjustment** (LM-Huber + prior gravitacional + escala focal + *horizon leveling*), distorção **Brown-Conrady**, **Graph-Cut α-expansion**, vinheta radial **Goldman IRLS**, **Multi-Band Blending Esférico 5 níveis** com **Normalized Convolution**, **PyrLK Optical Flow** na emenda, preenchimento de micro-buracos e **Nadir Patcher Gnomônico**.
* **Preview Incremental 2K em Tempo Real:** `SphereIncrementalAtlas` (`2048×1024`) com amostragem bilinear e reuso de `FragmentShader`.
* **Visualizador 360° GPU Nativo (`SpherePanoramaViewer`):** projeção perspectiva gnomônica via `shaders/sphere_viewer.frag` alinhada ao padrão GPano, suporte a texturas **4K** sem vazamento de VRAM, fallback 2D automático — além de `EquirectangularPanoramaViewer` como alternativa com giroscópio e teto 2K.
* **Gerenciamento de Armazenamento & Higiene de Disco:** limpeza automática do cache temporário da câmera após persistência em `Isolate`, API de detalhamento por sessão (`getSessionStorageInfo` / `listSessionStorageInfo` / `deleteRawFrames`) e tela reutilizável `SphereStorageManagementScreen`.
* **Plugin Desacoplado para Produção:** `SphereLogger.configure(...)` sem dependência obrigatória de `talker_flutter`, leitor JPEG SOF próprio (sem `image_size_getter`), progresso do stitching em um `Stream` Dart, `PrivacyInfo.xcprivacy` no iOS e `.pubignore`.

---

## 1. Visão Geral & Objetivos

Capturar e montar panoramas 360° reais diretamente em smartphones exige resolver cinco desafios críticos de engenharia:

1. **Travamento da UI (*capture stutter*) e acúmulo de cache:** cópias/escritas síncronas na *main isolate* travam o preview e o giroscópio, enquanto arquivos temporários da câmera podem duplicar o uso de disco. O plugin usa `CapturePersistenceIsolate` com escrita atômica (`.tmp` → `rename`) e limpeza automática do arquivo temporário de origem (`deleteSource: true`).
2. **Singularidade de ângulos de Euler (*gimbal lock*):** toda a orientação em tempo real opera em quaternions unitários `(x, y, z, w)` via `Rotation Vector` nativo (Android/iOS), com produto escalar 3D invariante nos polos (`+90°` / `-90°`).
3. **Variação fotométrica, vinheta, paralaxe e distorção de lente:** além da trava de AE/AF após o 1º disparo e orientação EXIF travada em retrato (`lockCaptureOrientation`), o motor nativo corrige distorção radial/tangencial **Brown-Conrady**, calibra vinheta radial (**Goldman IRLS**), alinha poses em **SO(3) × ℝ₊** com *gravity prior*, escolhe emendas ótimas via **Graph-Cut α-expansion**, alinha paralaxe local com **PyrLK** e combina frequências com **Multi-Band Blending (Normalized Convolution)**.
4. **Peso de binário e acoplamento em apps hospedeiros:** a substituição do OpenCV por C++17 puro reduziu o binário nativo Android em ~95%, enquanto a remoção de `talker_flutter` e `image_size_getter` evita conflitos de versão no app hospedeiro.
5. **Gestão de memória GPU e armazenamento em disco:** o visualizador GPU gerencia explicitamente `ImageInfo` e `FragmentShader` (evitando vazamentos de ~33,5 MB de VRAM por textura 4K), e a API de armazenamento permite apagar frames crus mantendo `panorama.jpg`, `session.json` e `session_metadata.json` intactos.

---

## 2. Arquitetura do Sistema

### Fluxograma de Arquitetura

```mermaid
flowchart TD
    A["Sensores IMU (Rotation Vector Android/iOS + fallback dchs_motion_sensors)"] --> B["Captura Guiada (SphereCaptureScreen / SpatialCaptureController)"]
    C["Câmera Mais Aberta (Camera2 nativo / CameraX + Trava AE/AF e Retrato)"] --> B
    B --> D["SphereIncrementalPreview (Atlas 2048x1024 Bilinear + Shader Reuse)"]
    B --> E["CapturePersistenceIsolate (Gravacao Atomica + Limpeza Cache Temp + session.json / session_metadata.json)"]
    E --> F{"Pipeline de Stitching"}
    F -->|Nativo 4K GPano Android/iOS| G["sphere_core C++17 Zero-OpenCV (FAST-9/rBRIEF -> 2pt RANSAC -> Joint BA -> Brown-Conrady -> Graph-Cut -> Vignette -> Multi-Band 5L -> PyrLK -> Nadir Patcher)"]
    F -->|Dart Isolate 2K / Remoto| H["EquirectangularStitchingService (ProcessingIsolate local ou Upload Multipart)"]
    G --> I["SpherePanoramaService.progressEvents (Stream Dart)"]
    G --> J["Panorama Equiretangular 4K (4096x2048 GPano XMP)"]
    H --> K["Panorama Equiretangular 2K (2048x1024)"]
    K --> L["RectilinearAiEditService (Opcional: Viewports Retilineos / Cubemap -> Backend Externo -> Blend-Back)"]
    J --> M["SpherePanoramaViewer (GPU FragmentShader sphere_viewer.frag + Fallback 2D)"]
    K --> N["EquirectangularPanoramaViewer (panorama_viewer ^3.0.0 + Giroscopio + Teto 2K)"]
    L --> N
    J --> O["SphereSessionStore & SphereStorageManagementScreen (Auditoria de Disco e Limpeza de Frames Crus)"]
```

### Estrutura de Camadas do Plugin

```text
sphere_360/
├── .pubignore                                             # Exclusão de builds, datasets e auditorias no pacote pub
├── shaders/
│   ├── sphere_panorama.frag                               # Shader do preview incremental durante a captura
│   └── sphere_viewer.frag                                 # Shader GPU perspectiva gnomônica GPano do visualizador 360°
├── ios/
│   ├── sphere_360.podspec                                 # CocoaPods (plugin Swift + PrivacyInfo.xcprivacy)
│   └── sphere_360/
│       ├── Package.swift                                  # SwiftPM (plugin Swift + PrivacyInfo.xcprivacy)
│       └── Sources/
│           └── sphere_360/
│               ├── Sphere360Plugin.swift                  # MethodChannel + EventChannel (orientation)
│               ├── RotationStreamHandler.swift            # CoreMotion quaternion stream
│               └── PrivacyInfo.xcprivacy                  # Privacy Manifest App Store
├── android/
│   ├── build.gradle.kts                                   # AGP + Kotlin (sem build nativo)
│   └── src/main/
│       └── kotlin/com/example/sphere_360/
│           ├── Sphere360Plugin.kt                         # MethodChannel + EventChannel (orientation)
│           ├── Camera2Controller.kt                       # Captura Camera2 nativa com guards API 28+
│           ├── CameraOpticsReader.kt                      # Intrínsecos, FOV e LENS_DISTORTION (Brown-Conrady)
│           └── RotationStreamHandler.kt                   # TYPE_ROTATION_VECTOR nativo
├── hook/build.dart                                        # Build hook: compila src/ com CMake e empacota a biblioteca no app
├── tool/ffigen.dart                                       # Gera lib/src/native/sphere_core_bindings.g.dart
├── src/
│   ├── CMakeLists.txt                                     # Alvo sphere_core (-O3, símbolos ocultos, páginas de 16 KB)
│   ├── include/sphere_core.h                              # API C exportada para o Dart
│   ├── sphere_core.cpp                                    # Motor C++17 (Graph-Cut, Multi-Band, BA, FAST/rBRIEF, PyrLK, Nadir)
│   ├── sphere_image.cpp                                   # Decodificação JPEG, orientação EXIF e features
│   ├── sphere_stitch.cpp                                  # Projeção, emendas, ganhos e composição 4K
│   ├── third_party/                                       # stb_image e stb_image_write
│   └── test/                                              # Testes nativos C++17 (ctest)
└── lib/
    ├── sphere_360.dart                                    # Barrel file público do plugin
    ├── core/
    │   ├── math/
    │   │   ├── quaternion_math.dart                       # Quaternions unitários, produto escalar 3D e projeção 2:1
    │   │   └── spherical_grid.dart                        # Grade esférica (0°, ±45°, ±90°) e busca de nó mais próximo
    │   └── isolates/
    │       ├── capture_persistence_isolate.dart           # Fila serial atômica em Isolate (+ deleteSource opcional)
    │       └── processing_isolate.dart                    # Stitching local em Dart, extração retilínea e blend-back
    ├── features/
    │   ├── capture/                                       # SpatialCaptureController, ImuSensorFusionService, SessionMetadata, SpatialHudPainter
    │   ├── processing/                                    # EquirectangularStitchingService, RectilinearAiEditService (cliente externo opcional)
    │   └── viewer/                                        # EquirectangularPanoramaViewer (panorama_viewer ^3.0.0 + teto 2K)
    └── src/
        ├── camera/                                        # Camera2Backend, FlutterCameraBackend, descoberta e calibração óptica
        ├── capture/
        │   ├── models/                                    # SphereCaptureSession, SphereStoredSession, SpherePanoramaResult, SphereSessionStorageInfo
        │   ├── presentation/                              # SphereCaptureScreen, SphereStorageManagementScreen, SpherePanoramaViewer, SphereIncrementalPreview
        │   ├── services/                                  # SphereSessionStore, SpherePanoramaService, SphereCaptureFinalizer
        │   ├── stitching/                                     # Orquestração do stitching: lentes, poses, metadados e chamadas FFI
        │   ├── guidance/                                  # Guias, estabilidade e rastreamento de captura
        │   ├── planning/ & optimization/ & coverage/      # Planejador esférico, cobertura e validação visual
        ├── native/                                        # Bindings gerados pelo ffigen (não editar)
        ├── logging/
        │   └── sphere_logger.dart                         # Logger desacoplado com callback plugável (SphereLogger.configure)
        └── orientation/                                   # Modelos e histórico sincronizado de orientação IMU
```

---

## 3. Núcleo Nativo C++17 Zero-OpenCV (`sphere_core`)

O núcleo fica em [`src/`](src/) e é o mesmo em todas as plataformas. O [*build hook*](https://dart.dev/tools/hooks) [`hook/build.dart`](hook/build.dart) o compila com [`native_toolchain_cmake`](https://pub.dev/packages/native_toolchain_cmake) sempre que o Flutter compila ou testa o app, e o Dart o chama pelos bindings `@Native` gerados com [`ffigen`](https://pub.dev/packages/ffigen). Não há JNI, nem código C++ no Gradle, SwiftPM ou CocoaPods.

- **Requisito:** CMake instalado na máquina de desenvolvimento, inclusive para builds iOS (por exemplo, `brew install cmake ninja`). O app hospedeiro não precisa de configuração extra.
- **Depois de alterar `src/include/sphere_core.h`:** regenere os bindings com `dart run tool/ffigen.dart`.
- **Divisão de trabalho:** o Dart lê a sessão, valida as poses e grava o relatório em um *isolate*; o C++ faz todo o trabalho por pixel, decodificando uma foto por vez.

| Estágio | Função C (`sphere_core.h`) | Algoritmo / Referência | Benefício |
| :--- | :--- | :--- | :--- |
| **1. Features & Matching** | `sphere_extract_features`, `sphere_match_in_window` | FAST-9 + Harris + rBRIEF (256-bit) com *8×8 Spatial Grid Bucketing* e Hamming/Lowe POPCNT, restrito à mesma elevação (gravidade) | Substitui OpenCV AKAZE/ORB (~15–55 MB → ~400 KB) e ativa refinamento visual no iOS. |
| **2. Estimação Robusta SO(3)** | `sphere_ransac_2pt_rotation` | 2-Point TRIAD RANSAC com pré-filtro angular + refinamento exato 4×4 Jacobi Horn/Davenport | Elimina *outliers* em pares sobrepostos em poucos milissegundos. |
| **3. Bundle Adjustment Conjunto** | `sphere_bundle_adjust_joint` | Levenberg-Marquardt + Huber loss + Cholesky exato + prior gravitacional anisotrópico + escala focal `f' = f·exp(s)` + *horizon leveling* | Fecha o loop 360° sem degraus e nivela o horizonte globalmente. |
| **4. Distorção de Lente** | `sphere_distort_point`, `sphere_undistort_point` | Modelo radial/tangencial **Brown-Conrady** (`k1, k2, k3, p1, p2`) | Corrige curvatura residual em lentes *ultra-wide* no BA e na composição 4K. |
| **5. Seleção de Emendas** | `sphere_graph_cut_seams` | Graph-Cut α-expansion (Dinic Min-Cut/Max-Flow) com wrap 360°, junções triplas e termos de fronteira | Move cortes para longe de bordas de objetos e regiões de paralaxe. |
| **6. Calibração de Vinheta** | `sphere_estimate_vignette` | IRLS Huber radial `V(r) = 1 + c1·r² + c2·r⁴` (Goldman, IEEE TPAMI 2010) | Remove escurecimento de cantos antes da fusão fotométrica. |
| **7. Fusão Multi-Band** | `sphere_mb_create/feed/blend/destroy` | Pirâmide Laplaciana esférica 5 níveis em RGB linear + **Normalized Convolution** (Knutsson & Westin) + reflexão polar | Transições suaves sem halos de borda nem artefatos nos polos. |
| **8. Fluxo Ótico na Emenda** | `sphere_estimate_seam_flow` | Lucas-Kanade piramidal iterativo (`PyrLK`, Bouguet) restrito à faixa de emenda com wrap 360° | Mitiga fantasmas residuais por paralaxe em objetos próximos. |
| **9. Micro-Buracos & Nadir** | `sphere_fill_micro_holes`, `sphere_patch_nadir` | Preenchimento de micro-triângulos + disco tangente gnomônico `192×192` com difusão harmônica SOR em espaço linear | Fecha falhas no nadir mantendo métrica real de cobertura fotográfica separada. |

---

## 4. Recursos do Plugin Flutter & Guia Rápido de Uso

### 4.1 Logger Desacoplado (`SphereLogger`)
O plugin não depende mais de `talker_flutter`. Por padrão escreve via `dart:developer.log`; o aplicativo hospedeiro pode conectar Talker, Sentry, Crashlytics ou logger próprio na inicialização:

```dart
SphereLogger.configure((level, message, {tag, error, stackTrace}) {
  // Redirecione para Talker, Sentry, Crashlytics, etc.
  debugPrint('[$level][${tag ?? 'Sphere360'}] $message');
});
```

### 4.2 Progresso do Stitching
`SpherePanoramaService.progressEvents` emite eventos em tempo real durante `SpherePanoramaService.generate(...)`, nas etapas `reading_frames`, `refining_pose`, `projecting`, `optimizing_seams`, `composing_4k`, `encoding` e `done`:

```dart
final panoramaService = SpherePanoramaService();
final sub = panoramaService.progressEvents.listen((event) {
  final stage = event['stage'] as String? ?? 'Processando';
  final progress = (event['progress'] as num?)?.toDouble() ?? 0.0;
  debugPrint('$stage: ${(progress * 100).round()}%');
});
```

### 4.3 Visualizadores 360°
- **`SpherePanoramaViewer` (Recomendado para panoramas 4K nativos):** usa `shaders/sphere_viewer.frag` com projeção perspectiva gnomônica na convenção GPano exata do stitcher nativo, gerenciamento seguro de VRAM (`ImageInfo` e `FragmentShader` descartados no `dispose()`) e fallback 2D automático.
- **`EquirectangularPanoramaViewer` (Alternativa com giroscópio e teto 2K):** encapsula `panorama_viewer ^3.0.0` com `ResizeImage.resizeIfNeeded(2048, 1024, provider)` e suporte a `SensorControl.orientation`.

### 4.4 Preview Incremental 2K durante a Captura
`SphereIncrementalAtlas` opera em **`2048×1024`** com amostragem bilinear e reutilização de `FragmentShader` (`shaders/sphere_panorama.frag`), atualizando a esfera ao vivo sem recriar shaders por frame.

### 4.5 Gerenciamento de Armazenamento e Limpeza de Frames Crus
O `SphereSessionStore` expõe auditoria detalhada de disco por sessão e limpeza segura de arquivos brutos, acompanhados pela tela pronta **`SphereStorageManagementScreen`**:

```dart
final store = const SphereSessionStore();

// Lista sessões ordenadas por tamanho total em disco
final items = await store.listSessionStorageInfo();

// Remove frame_*.jpg e relatórios diagnósticos preservando
// panorama.jpg, session.json e session_metadata.json
final freedBytes = await store.deleteRawFrames(sessionId);
debugPrint('Liberados: ${SphereSessionStorageInfo.formatBytes(freedBytes)}');
```

Para abrir a tela reutilizável de gestão de armazenamento diretamente no app hospedeiro:

```dart
Navigator.of(context).push(
  MaterialPageRoute<void>(
    builder: (_) => SphereStorageManagementScreen(
      onStorageChanged: () => reloadGallery(),
    ),
  ),
);
```

### 4.6 Contrato de Metadados (`session.json` e `session_metadata.json`)
`SphereSessionStore.saveSession` persiste atomicamente em `Isolate`:
- `session.json` — manifesto consumido pelos stitchers nativos Android/iOS (incluindo `cameraCalibration`, `intrinsicCalibration`, `distortion` Brown-Conrady e sincronização de timestamps).
- `session_metadata.json` — contrato fortemente tipado (`SessionMetadata`) com poses em quaternion, Euler derivado e FOV por frame para o pipeline Dart/remoto (`EquirectangularStitchingService`).

Ambos os manifestos e o `panorama.jpg` são preservados quando `deleteRawFrames(sessionId)` é executado.

---

## 5. Matemática Espacial

### 5.1 Quaternions vs. Ângulos de Euler
Toda a orientação em tempo real é representada como quaternion unitário `q = (x, y, z, w)` (`||q|| = 1`), eliminando *gimbal lock* no zênite (`+90°`) e nadir (`-90°`). O eixo óptico da câmera traseira (`-Z` local) no mundo é:

```text
v_cam = normalize(q * (0, 0, -1) * q⁻¹)
```

### 5.2 Grade Esférica & Auto-Shutter
- `SphericalGrid.standardRings()` gera 5 faixas de latitude (`0°`, `±45°`, `±90°`) com vetores unitários pré-computados `v_target = (cos(φ)·sin(θ), cos(φ)·cos(θ), sin(φ))`.
- O erro angular `α = arccos(clamp(dot(v_cam, v_target), -1, 1))` libera o auto-shutter quando `α < 2,5°`, velocidade angular `ω ≤ 6,0 °/s` sustentada por `160 ms` e fora do *cooldown* (`450 ms`).

### 5.3 Mapeamento Equiretangular 2:1 & Distorção Brown-Conrady
- Convenção equiretangular GPano (`4096×2048` nativo ou `2048×1024` no pipeline Dart):
  - `lon = π - 2π·u` (`u ∈ [0, 1)` com wrap periódico horizontal)
  - `lat = π/2 - π·v` (`v ∈ [0, 1]`)
- Distorção direta Brown-Conrady (`(xu, yu) → (xd, yd)`):
  - `r² = xu² + yu²`, `rad = 1 + k1·r² + k2·r⁴ + k3·r⁶`
  - `xd = xu·rad + 2·p1·xu·yu + p2·(r² + 2·xu²)`
  - `yd = yu·rad + p1·(r² + 2·yu²) + 2·p2·xu·yu`

---

## 6. Stack de Pacotes & Empacotamento de Produção

| Camada | Pacote / Componente | Papel no Plugin | Notas de Produção |
| :--- | :--- | :--- | :--- |
| **Núcleo Nativo** | `sphere_core` (C++17) | Stitching 4K completo (`hooks` + `native_toolchain_cmake` + `ffigen`) | Zero OpenCV; compilado com `-O3 -fvisibility=hidden` (~240 KB no iOS, ~400 KB no Android arm64). Exige CMake na máquina de desenvolvimento. |
| **Câmera** | `camera: ^0.12.2` + `Camera2Controller` nativo | Preview, seleção da lente mais aberta, trava AE/AF e orientação retrato | Guards `Build.VERSION_CODES.P` (API 28+) para calibração/distorção no Android. |
| **Armazenamento** | `path_provider: ^2.1.6` | Persistência de sessões, manifestos e auditoria de disco | Limpeza automática de arquivos temporários da câmera em `CapturePersistenceIsolate`. |
| **Logger** | `SphereLogger` (nativo `dart:developer`) | Logging desacoplado com callback `SphereLogger.configure` | `talker_flutter` e `image_size_getter` foram removidos do plugin para zero conflito de versão. |
| **Pipeline Espacial Dart** | `dchs_motion_sensors: ^3.0.0`, `vector_math: ^2.4.4`, `image: ^4.5.4`, `panorama_viewer: ^3.0.0` | Fallback IMU, álgebra `Float64`, `ProcessingIsolate` / `RectilinearAiEditService` e `EquirectangularPanoramaViewer` | Usados pelo pipeline modular em `lib/core/` e `lib/features/`. |
| **Edição Retilínea por IA (Opcional)** | `RectilinearAiEditService` | Extração de viewports retilíneos/cubemap e *blend-back* com *feathering* | Cliente agnóstico de backend (via interface `RectilinearAiEditor` ou endpoint HTTP externo); o antigo servidor local `backend/server.py` foi removido. |
| **Hardening Release** | `PrivacyInfo.xcprivacy`, `.pubignore` | Conformidade App Store e pacote limpo | Exclui artefatos/builds da publicação. |

---

## 7. Recomendações de Hardware e Configurações de Captura

| Componente / Parâmetro | Mínimo Suportado | Recomendado para Produção | Justificativa Técnica |
| :--- | :--- | :--- | :--- |
| **Câmera Principal (Wide ~24–28mm)** | **12 MP** (FOV H ≥ 65°) | **12 MP – 50 MP** em modo *pixel binning* 12 MP (4:3) | Menor ruído em ambientes internos e captura rápida sem gargalo de I/O. |
| **Câmera Ultra-Wide (~13–16mm)** | **8 MP** (FOV H ≥ 95°) | **12 MP – 48 MP** com calibração `LENS_DISTORTION` | Menos frames por esfera, menos emendas e correção Brown-Conrady nativa. |
| **Sensores IMU** | Acelerômetro + Giroscópio físico (`TYPE_GAME_ROTATION_VECTOR`) | **IMU 6-eixos + Magnetômetro** (`TYPE_ROTATION_VECTOR` / `CMMotionManager` ≥ 60 Hz) | Garante estabilidade do auto-shutter e alinhamento inicial preciso para o Bundle Adjustment. |
| **RAM** | **4 GB** | **6 GB – 8 GB+** | Decodificação sob demanda (1 frame por vez no iOS/Android) + composição 4K (`4096×2048`). |
| **Armazenamento Livre** | **500 MB** | **2 GB+** | Após gerar o `panorama.jpg`, o app pode liberar ~90% do espaço da sessão via `deleteRawFrames`. |
| **Textura no Viewer** | **2048 × 1024** (`2K`) | **4096 × 2048** (`4K`) no `SpherePanoramaViewer` GPU (ou `2048×1024` no `EquirectangularPanoramaViewer`) | O shader GPU descarta `ImageInfo` explicitamente (~33,5 MB em 4K) evitando vazamento de VRAM. |

---

## 8. Testes e Validação

```bash
# 1. Análise estática (plugin e app de exemplo)
flutter analyze
(cd example && flutter analyze)

# 2. Testes unitários e de widget Flutter/Dart
flutter test

# 3. Testes unitários do núcleo nativo C++17 (sphere_core)
cmake -S src -B build/sphere_core -DSPHERE_CORE_TESTS=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/sphere_core && ctest --test-dir build/sphere_core --output-on-failure

# 4. Testes unitários Kotlin (Android)
(cd example/android && ./gradlew :sphere_360:testDebugUnitTest)

# 5. Stitching de ponta a ponta em um dispositivo ou simulador
(cd example && flutter test integration_test/panorama_test.dart -d <device>)
```

---

## 9. Documentos Complementares

- [AUDITORIA_TECNICA_SPHERE360.md](AUDITORIA_TECNICA_SPHERE360.md) — Auditoria técnica #1 (diagnóstico inicial de visão computacional e PDI).
- [AUDITORIA_TECNICA_SPHERE360_2.md](AUDITORIA_TECNICA_SPHERE360_2.md) — Auditoria técnica #2 (pós-4 fases, correções P0/P1/P2 e engenharia de plugin Flutter).
- [ios/STITCHING.md](ios/STITCHING.md) — Notas históricas e decisões iniciais do porte iOS.
