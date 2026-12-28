# Auditoria Técnica #2 — Sphere360 (Pós-Implementação das 4 Fases + Engenharia de Plugin Flutter)

**Escopo:** Revisão pós-implementação do núcleo compartilhado em C++17 (`sphere_core`), pipeline de visão computacional e PDI (Android Kotlin/JNI + iOS Swift/C++), câmera/óptica, shader/visualizador 360° em GPU e auditoria completa de arquitetura, empacotamento, peso de binário e acoplamento do plugin Flutter para uso comercial em aplicativos hospedeiros.

---

## 1. Balanço das 4 Fases Implementadas

A evolução técnica em relação à Auditoria #1 foi muito expressiva. Os testes nativos do núcleo C++17 (`cpp_tests/sphere_core_test.cpp`) compilaram em `-std=c++17 -O2` e passaram nos 6 cenários de teste (`testVignette`, `testGraphCut`, `testMultiBand`, `testNadirPatch`, `testRansac2Pt`, `testJointBA`).

| Frente | Status | Evidência Verificada |
| :--- | :--- | :--- |
| **Remoção total da IA** | Concluído | `backend/`, `SphereAiEnhancementService` e use cases de IA removidos; `resizeJpeg` removido de Android/iOS. |
| **Núcleo C++17 compartilhado** | Concluído (com bugs sutis abaixo) | `ios/sphere_360/Sources/sphere_core/sphere_core.cpp`, `android/src/main/cpp/sphere_jni.cpp`, `CMakeLists.txt`, `Package.swift`, `sphere_360.podspec`. |
| **Guards API 28 + Still Quality (Android)** | Concluído | `CameraOpticsReader.kt` e `Camera2Controller.kt` protegidos com `Build.VERSION_CODES.P`; `applyPreviewQuality()` incluído na `TEMPLATE_STILL_CAPTURE`. |
| **OOM no iOS e I/O redundante** | Concluído | iOS decodifica 1 frame por vez em `autoreleasepool`; Android usa `decodeOrientedSize()` e eliminou as 5 cópias 4K redundantes em disco. |
| **AKAZE + 2-pt TRIAD RANSAC + Joint Focal BA + Horizon Leveling** | Concluído no Android / **Pendente no iOS** | Derivação analítica de `dBearingDLogFocal` e Jacobianos cruzados $H_{i,s}, H_{j,s}$ em `sphere_core.cpp` matematicamente exata. |
| **DIS Optical Flow na emenda** | Concluído no Android / **Pendente no iOS** | `SphereSeamFlowAligner.kt` implementado via OpenCV `DISOpticalFlow`. |
| **Nadir Gnomônico Linear** | Concluído | `sphere_patch_nadir` opera em disco tangente `192×192` com SOR harmônico em espaço linear apenas em pixels não cobertos. |
| **Visualizador 360° GPU** | Concluído (com memory leak abaixo) | `shaders/sphere_viewer.frag` com convenção equiretangular GPano alinhada ao gerador. |
| **Distorção Brown-Conrady (`LENS_DISTORTION`)** | **Não implementado** | Lida na calibração, mas nunca aplicada na projeção pinhole nem no BA. |

---

## 2. Bugs Reais Encontrados nesta 2ª Auditoria (Visão Computacional, PDI e GPU)

### Críticos

#### 1. Inversão de Polaridade (Source vs. Sink) e Falta de Termos de Fronteira no Graph-Cut C++
- **Onde:** `ios/sphere_360/Sources/sphere_core/sphere_core.cpp` (L514–L570).
- **Causa raiz matemática:**
  Em `sphere_core.cpp` (L564–L568), a convenção adotada é:
  - $u \in S$ (`inSourceSet(u)`) $\iff$ pixel $u$ **expande para $\alpha$**;
  - $u \in T$ $\iff$ pixel $u$ **mantém seu rótulo atual $l_p$**.

  Porém, no bloco de nós auxiliares para pares onde $l_p \neq l_q$ (ambos $\neq \alpha$, L538–L546):
  ```cpp
  dinic.addUndirectedEdge(u, aux, wPA);
  dinic.addUndirectedEdge(v, aux, wQA);
  dinic.addEdge(aux, sink, wPQ); // <-- INVERTIDO!
  ```
  Testando os cortes sob a convenção $S = \alpha,\; T = \text{keep}$ (Boykov, Veksler & Zabih, *IEEE TPAMI 2001*):
  - Quando $u \in S, v \in S$ (ambos viram $\alpha$, custo real = **0**), o grafo corta `aux -> sink` e paga $\min(w_{pq}, w_{p\alpha} + w_{q\alpha}) > 0$.
  - Quando $u \in T, v \in T$ (mantêm $l_p \neq l_q$, custo real = **$w_{pq}$**), o grafo coloca `aux ∈ T` e paga **0**.
  - **Motivo:** o fallback Kotlin (`SphereGraphCutSeamFinder.kt` L196) usava a convenção inversa ($S = \text{keep}, T = \alpha$), onde `aux -> sink` era correto; ao portar para C++, inverteram $S/T$ mas mantiveram `aux -> sink`.
  - **Correção exata:** substituir `dinic.addEdge(aux, sink, wPQ)` por `dinic.addEdge(source, aux, wPQ)`.
- **Segundo bug no mesmo bloco:** ao contrário do fallback Kotlin (`SphereGraphCutSeamFinder.kt` L128–L137), `sphere_core.cpp` **omite totalmente os termos de fronteira** (`boundaryTerm`) contra pixels vizinhos fora da máscara válida de $\alpha$ (`activeIdx[q] < 0`). Isso permite que $\alpha$ expanda até a borda de sua máscara válida sem pagar penalidade de emenda contra os rótulos adjacentes fixos.
- **Por que o teste unitário não detectou:** `testGraphCut` em `cpp_tests/sphere_core_test.cpp` testa apenas 2 rótulos (`0` e `1`), caso em que o ramo de junção tripla (`lp != lq && lp != alpha && lq != alpha`) nunca é executado. **Ação:** adicionar teste unitário com 3 rótulos em junção tripla.

#### 2. Normalized Convolution Incompleta e Código Morto em `sphere_mb_feed` (Halo de Borda)
- **Onde:** `ios/sphere_360/Sources/sphere_core/sphere_core.cpp` (L685–L707).
- **Causa raiz:**
  ```cpp
  float baseR = (upV[i] > 1e-4f) ? (upR[i] / std::min(1.0f, upV[i] + 1e-6f)) : gR[l][i];
  ...
  if (upV[i] > 0.25f) {
      baseR = upR[i]; // <-- sobrescreve o cálculo acima!
  }
  ```
  As 3 primeiras atribuições de `baseR/G/B` são código morto imediatamente sobrescrito. Mais grave: `gR[l+1]` já foi zerado onde `gV[l+1] <= 1e-4f`, logo `upsampleSpherical(gR[l+1])` na borda válida da foto (onde `upV[i]` está entre `0.25` e `1.0`) interpola com `0` fora da máscara, subestimando a banda de baixa frequência e reintroduzindo halos na borda de cada frame.
- **Correção exata (Knutsson & Westin, *CVPR 1993*):** preservar os buffers pré-multiplicados `gR_pre[l+1]` (antes da divisão por `gV[l+1]`), aplicar `upR_pre = upsampleSpherical(gR_pre[l+1])` e calcular `baseR = (upV[i] > 1e-4f) ? (upR_pre[i] / upV[i]) : gR[l][i]`.

#### 3. Vazamento de Memória (33,5 MB de VRAM) e Alocação de Shader por Frame no `SpherePanoramaViewer`
- **Onde:** `lib/src/capture/presentation/widgets/sphere_panorama_viewer.dart` (L73–L88 e L223).
- **Causa raiz:**
  1. Em `_resolveImage()`, `ImageStreamListener` armazena `info.image` diretamente sem reter nem dar `dispose()` no `ImageInfo` anterior nem no `State.dispose()`. Cada panorama 4K (`4096×2048` RGBA) ocupa **33,5 MB** de memória de textura GPU; não liberar `ImageInfo` gera vazamento de VRAM ou exceção `Image has been disposed` quando o cache do Flutter recicla a entrada.
  2. Em `_EquirectangularPerspectivePainter.paint()`, `final shader = program.fragmentShader();` é instanciado **a cada frame (60–120 FPS)** durante o gesto sem reutilização nem `dispose()`.
- **Correção:** manter `ImageInfo? _imageInfo` e `ui.FragmentShader? _shader` no `State`, chamando `_imageInfo?.dispose()` antes de atribuir o novo `info` e liberando ambos em `State.dispose()`.

### Altos

#### 4. Distorção Radial/Tangencial Brown-Conrady Continua Não Aplicada
- **Onde:** `SphereReferencePanoramaGenerator.kt` (L29, L276), `SpherePoseRefiner.kt` (L70), `SpherePanoramaGenerator.swift` (L34).
- **Evidência:** `grep` confirmou que `LENS_DISTORTION` é lida em `CameraOpticsReader.kt` e persistida no JSON, mas nunca entra no modelo de câmera `K(fx, fy, cx, cy)`. Em lentes ultrawide com distorção residual não corrigida pelo ISP, o erro radial nas bordas compromete o alinhamento geométrico e o fechamento de vértices.

#### 5. Lacunas de Paridade e Bug de Vinheta no iOS
- **Onde:** `ios/sphere_360/Sources/sphere_360/SpherePanoramaGenerator.swift` (L110–L122, L224, L253) e `CameraOpticsReader.swift`.
- **Problemas encontrados:**
  1. **Pose Refinement desativado no iOS:** `sphere_ransac_2pt_rotation` e `sphere_bundle_adjust_joint` já estão compilados no iOS via `sphere_core.cpp`, mas o iOS retorna `DISABLED` porque não há extrator de features conectado.
  2. **Vinheta não aplicada na composição 4K do iOS:** o código estima `vigC1, vigC2` e aplica no low-res do Multi-Band (L164), mas **não aplica** `vigC1, vigC2` em `sampleRay()` durante a renderização 4K (L224).
  3. **Color-gated feathering ainda presente no iOS (L253):** `gate = (0.22 - diff) / 0.14` ainda pode gerar degraus secos em regiões de paralaxe/exposição no iOS.
  4. **Óptica iOS:** `CameraOpticsReader.swift` ainda lê `format.videoFieldOfView` (FOV de vídeo) e retorna `intrinsicCalibration: []`.

### Médios

#### 6. Progresso no Android Ignorado pelo Dart
- **Onde:** `lib/src/capture/services/sphere_capture_finalizer.dart` (L262).
- **Problema:** `Sphere360Plugin.kt` agora registra `EventChannel("sphere_360/progress")`, mas o código Dart ainda condiciona a assinatura a `if (Platform.isIOS)`, deixando a UI Android sem barra de progresso real.

#### 7. Captura Camera2 Sem Controle de OIS/EIS, `DISTORTION_CORRECTION_MODE` e `SENSOR_SENSITIVITY` (ISO)
- **Onde:** `android/src/main/kotlin/com/example/sphere_360/Camera2Controller.kt`.
- **Problema:** OIS/EIS ativos deslocam o ponto principal $(c_x, c_y)$ frame a frame; `DISTORTION_CORRECTION_MODE_HIGH_QUALITY` não é solicitado explicitamente (API 28+); e `SENSOR_SENSITIVITY` (ISO) não é salvo junto a `SENSOR_EXPOSURE_TIME`, impedindo a normalização radiométrica física $I_{\text{rad}} \propto I_{\text{lin}} / (t_i \cdot \text{ISO}_i)$.

#### 8. Métrica de Cobertura Inflada pelo Nadir Patcher e Warning Obsoleto
- **Onde:** `sphere_core.cpp` (L903) e `SphereReferencePanoramaGenerator.kt` (L137, L159, L168).
- **Problema:** `sphere_patch_nadir` marca `covered[p] = 1` in-place, fazendo `projectedPixelPercent` incluir pixels sintéticos preenchidos no nadir em vez da cobertura fotográfica real. Além disso, o relatório JSON ainda emite o aviso legado sobre "ICM determinístico" mesmo executando Graph-Cut.

---

## 3. Auditoria de Especialista em Plugin Flutter (Acoplamento, Peso e Multi-App)

Para que o `sphere_360` seja integrado como dependência limpa em aplicativos hospedeiros de produção (sem inflar APK/IPA, sem gerar conflitos de versão e com API ergonômica), foram identificados os seguintes pontos críticos:

### 3.1. Peso de Binário (APK / AAB / IPA) — Impacto Crítico do OpenCV

| Componente | Impacto Atual no App Hospedeiro | Diagnóstico |
| :--- | :--- | :--- |
| **`org.opencv:opencv:4.10.0`** (`android/build.gradle.kts` L87) | **+15 a 20 MB** por ABI (`arm64-v8a`) / **+45 a 55 MB** em APK universal | O AAR oficial empacota módulos inteiros não usados (`dnn`, `ml`, `objdetect`, `videoio`, `calib3d`, `stitching`). Hoje o plugin usa OpenCV **apenas** para `AKAZE` e `DISOpticalFlow`; todo o resto já está em `sphere_core.cpp` puro! |
| **`libsphere_core.so`** (`CMakeLists.txt`) | **< 150 KB** | Muito leve, mas compila sem `-fvisibility=hidden`, `-ffunction-sections`, `-fdata-sections` e `-Wl,--gc-sections` para stripping ótimo em Release. |
| **`camera: ^0.12.2`** (`pubspec.yaml`) | **+2 a 4 MB** (CameraX + libs nativas + `camera_avfoundation`) | No Android, o plugin já possui `Camera2Controller` nativo completo; carregar `camera` duplica a stack de câmera e adiciona risco de conflito de versão se o app hospedeiro já usar outra versão do pacote `camera`. |
| **`talker_flutter: ^5.3.0`** (`pubspec.yaml` + `sphere_logger.dart`) | UI de logs + dependências transitivas + **alto risco de conflito de versão** | `sphere_logger.dart` faz `export 'package:talker_flutter/talker_flutter.dart';`, acoplando obrigatoriamente o app hospedeiro ao Talker e à versão `^5.3.0`. |

#### Recomendação Arquitetural para Redução de ~95% do Peso Nativo
1. **Eliminar a dependência do OpenCV AAR (~15–55 MB -> < 300 KB total):**
   - Implementar em `sphere_core.cpp` (C++17 puro):
     - **Detector/Descritor:** FAST-9 + Harris response + rBRIEF (escala piramidal) ou AKAZE simplificado (~350 linhas C++17).
     - **Alinhamento local na emenda:** fluxo ótico piramidal Lucas-Kanade denso em patches ou PatchMatch 1D/2D restrito à `seamBand` (~250 linhas C++17).
   - **Duplo benefício imediato:** reduz o peso do plugin no Android de **~20–55 MB para < 300 KB** E **ativa Pose Refinement + Alinhamento Local de Paralaxe no iOS automaticamente** (100% de paridade Android/iOS sem OpenCV!).
2. **Desacoplar `talker_flutter`:**
   - Remover `talker_flutter` de `pubspec.yaml`.
   - Expor em `SphereLogger` um callback plugável (`void Function(SphereLogLevel, String, String, Object?, StackTrace?)`) com fallback padrão em `dart:developer.log`. O app hospedeiro que usa `Talker`, `Sentry` ou `Crashlytics` conecta seu próprio logger em 3 linhas.
3. **Remover `image_size_getter`:**
   - Substituir por um leitor leve (~40 linhas Dart) de cabeçalho JPEG (`SOF0`/`SOF2` + EXIF orientation), eliminando mais uma dependência transitiva.
4. **Consolidar captura nativa ou tornar `camera` opcional:**
   - Se o plugin já mantém `Camera2Controller` no Android, adicionar um `AVFoundationCameraController` enxuto no iOS (com `AVCapturePhotoOutput`, `cameraCalibrationData` real e lock determinístico de AE/AWB/AF) permite **remover `camera: ^0.12.2` completamente**, eliminando conflitos de versão e entregando intrínsecos reais no iOS.

### 3.2. Proteção R8/ProGuard, Privacidade iOS e Namespace

1. **Falta `consumerProguardFiles` no Android (`android/build.gradle.kts`):**
   - Apps de produção compilam com `isMinifyEnabled = true` (R8). Sem `consumerProguardFiles("consumer-rules.pro")` mantendo `com.example.sphere_360.SphereNativeCore` e seus métodos `native*`, o R8 pode renomear ou remover a classe/métodos chamados pelo JNI (`Java_com_example_sphere_1360_SphereNativeCore_*`), causando `UnsatisfiedLinkError` apenas em builds **Release**!
   - Adicionar `android/consumer-rules.pro`:
     ```proguard
     -keep class com.example.sphere_360.SphereNativeCore { *; }
     ```
2. **Privacy Manifest (`PrivacyInfo.xcprivacy`) comentado no iOS:**
   - Tanto `ios/sphere_360.podspec` (L36) quanto `ios/sphere_360/Package.swift` (L31) mantêm `PrivacyInfo.xcprivacy` comentado. A App Store exige Privacy Manifest para plugins que acessam timestamps/filesystem/sensores; deve ser habilitado em ambos.
3. **Namespace e Metadados de Produção:**
   - Alterar `package="com.example.sphere_360"` (`pubspec.yaml`, `android/build.gradle.kts`, `AndroidManifest.xml`, JNI) para um domínio reverso definitivo antes de publicar ou distribuir internamente.
   - Remover imports não usados em `Sphere360Plugin.kt` (`Bitmap`, `BitmapFactory`, `ByteArrayOutputStream`).
   - Revisar `environment.sdk: ^3.13.5` em `pubspec.yaml` para compatibilidade ampla com versões estáveis do Dart/Flutter usadas pelos apps hospedeiros.

### 3.3. Higiene de Empacotamento (`.pubignore` Ausente)

- O repositório atualmente ocupa **5,7 GB** em disco (`example/` 4,2 GB, `tool/` 904 MB, `build/` 112 MB, além de ~10 MB de imagens `.jpg`/`.jpeg` na raiz e scripts Python em `codigo_algoritmo_sphere360/` e `sphere_py/`).
- **Não existe `.pubignore`.** Criar `.pubignore` na raiz excluindo:
  ```gitignore
  build/
  example/build/
  tool/
  codigo_algoritmo_sphere360/
  sphere_py/
  cpp_tests/
  *.jpg
  *.jpeg
  AUDITORIA_*.md
  ```
- **Localização do `sphere_core`:** `android/src/main/cpp/CMakeLists.txt` referencia `../../../../ios/sphere_360/Sources/sphere_core`. Embora funcione no repositório atual, o padrão oficial para plugins Flutter multiplataforma C++ é manter o código compartilhado em `src/` na raiz do plugin (referenciado por Android CMake e iOS podspec/SwiftPM).

### 3.4. Superfície de API Pública (`lib/sphere_360.dart`)

- Atualmente `lib/sphere_360.dart` exporta **37 arquivos**, expondo detalhes internos de implementação (`Camera2Service`, `Camera2Models`, `SphereCapturePlanRunner`, `SphereCaptureOptimizer`, `SphereCaptureVisualValidation`, etc.).
- **Recomendação (Facade Estável):**
  - Expor uma superfície enxuta e versionável:
    - Widgets de alto nível: `SphereCaptureScreen`, `SpherePanoramaViewer`.
    - Serviços/Controller: `SpherePanoramaService`, `SphereSessionStore`, `SphereLogger` (com callback).
    - Modelos públicos: `SphereCaptureSession`, `SphereStoredSession`, `SpherePanoramaResult`, `SphereOrientation`.
  - Mover classes internas de câmera/planejamento/otimização para fora do barrel file principal (ou para um entrypoint secundário `package:sphere_360/advanced.dart`), garantindo retrocompatibilidade sem quebrar apps hospedeiros a cada refatoração interna.

---

## 4. Plano de Ação Priorizado (Para Fechar 100% Pronto para Mercado)

| Prioridade | Ação | Ganho Direto |
| :--- | :--- | :--- |
| **P0 (Imediato)** | Corrigir `source -> aux` e adicionar termos de fronteira em `sphere_graph_cut_seams` (`sphere_core.cpp`) + teste de 3 rótulos. | Corrige bug matemático silencioso nas emendas triplas em produção (Android e iOS). |
| **P0 (Imediato)** | Corrigir `sphere_mb_feed` com `upsampleSpherical(gR_pre)` / `upV` (Normalized Convolution real). | Elimina halos residuais de borda no Multi-Band Blending. |
| **P0 (Imediato)** | Corrigir leak de `ImageInfo` (33,5 MB VRAM) e reutilizar `FragmentShader` em `SpherePanoramaViewer`. | Elimina vazamento de memória GPU e jank ao visualizar panorâmicas. |
| **P0 (Imediato)** | Adicionar `consumer-rules.pro` (R8/ProGuard) para `SphereNativeCore` e habilitar `PrivacyInfo.xcprivacy` no iOS. | Evita crash `UnsatisfiedLinkError` em builds Release e rejeição na App Store. |
| **P1 (Alto)** | Implementar undistortion Brown-Conrady (`k1, k2, k3, p1, p2`) em C++17 (`sphere_core.cpp`) e conectar no Android/iOS; aplicar `vigC1/vigC2` no 4K do iOS; remover `if (Platform.isIOS)` do progresso no Dart. | Corrige distorção ultrawide, equaliza vinheta no iOS e ativa progresso no Android. |
| **P1 (Alto — Peso/Acoplamento)** | Remover `talker_flutter` e `image_size_getter` do `pubspec.yaml`, criar `.pubignore`, adicionar flags `-fvisibility=hidden` / `--gc-sections` no CMake e enxugar `lib/sphere_360.dart`. | Plugin plug-and-play sem conflitos de dependência em qualquer app hospedeiro. |
| **P2 (Estratégico — Zero OpenCV + Paridade iOS)** | Portar extração de features (FAST/rBRIEF ou AKAZE) + fluxo local na emenda para `sphere_core.cpp` e remover `org.opencv:opencv:4.10.0`. | **Reduz o APK em ~15–55 MB** e entrega Pose Refinement + Flow Aligner 100% idênticos no Android e iOS. |
