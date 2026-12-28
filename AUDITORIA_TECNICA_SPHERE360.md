# Auditoria Técnica Completa — Sphere360 (Pipeline Local de Panorama 360° sem IA)

**Escopo:** Captura nativa (Android Camera2 / iOS AVFoundation), sensores IMU, geometria Dart, pipeline de stitching local (Kotlin e Swift), shader/visualizador, backend de IA e inspeção visual das panorâmicas reais geradas no repositório (`panorama_reference_multiband.jpg` e `panorama_edge60pro_uw.jpg`).

## Conclusão Executiva

Descartar a IA generativa é a decisão técnica e comercial correta. O pipeline de IA atual (`backend/server.py` e `lib/src/capture/services/sphere_ai_enhancement_service.dart`) rebaixa a resolução para `2048×1024`, adiciona custo e latência, cria dependência de rede e introduz risco de alucinação geométrica e quebra de continuidade horizontal ($0^\circ/360^\circ$).

**Todos os artefatos visíveis nas panorâmicas do repositório têm causas raiz geométricas e fotométricas determinísticas**, perfeitamente resolvíveis localmente com algoritmos clássicos e validados da literatura de Visão Computacional e Processamento Digital de Imagens.

---

## 1. Bugs Encontrados no Código (Priorizados por Severidade)

### Críticos (Crash, OOM ou Quebra Visual Direta)

1. **Risco de crash por API Level no Android (`minSdk = 24`)**
   - Em `android/src/main/kotlin/com/example/sphere_360/CameraOpticsReader.kt` (L175–L223), o código guarda `LENS_DISTORTION`, `LENS_POSE_REFERENCE` e `DISTORTION_CORRECTION_AVAILABLE_MODES` sob `Build.VERSION_CODES.M` (API 23). Essas chaves foram introduzidas na **API 28 (Android P)**.
   - Em `android/src/main/kotlin/com/example/sphere_360/Camera2Controller.kt` (L207–L210), `CaptureResult.DISTORTION_CORRECTION_MODE` é lido sem guarda de API 28. Em aparelhos Android 7/8 isso pode falhar em runtime.

2. **Risco severo de OOM (Jetsam Kill) e falta de paridade no iOS**
   - Em `ios/sphere_360/Sources/sphere_360/SpherePanoramaGenerator.swift` (L93–L108), todos os frames decodificados (`2048×1536` RGBA ≈ 12,5 MB cada) são mantidos em RAM simultaneamente (`struct Frame { let image: Raster }`). Em uma captura de 35–40 fotos, o pico passa facilmente de **600–700 MB** somando projeções e o buffer 4K.
   - O iOS **não executa** refinamento de pose (`pose_refinement` cai sempre em `DISABLED`/`FALLBACK`, `SpherePanoramaGenerator.swift` L110–L122), **não possui** Multi-Band Blending, ganho RGB por canal, preenchimento de micro-buracos nem correção de distorção.
   - `ios/sphere_360/Sources/sphere_360/CameraOpticsReader.swift` (L22–L44) retorna `intrinsicCalibration: []` e usa `format.videoFieldOfView` (FOV de vídeo, frequentemente cropado/estabilizado), em vez da matriz intrínseca real de foto (`AVCameraCalibrationData`).

3. **Distorção de lente (Brown-Conrady) lida mas nunca aplicada**
   - `CameraOpticsReader.kt` (L175–L180) coleta `LENS_DISTORTION`, mas `SphereReferencePanoramaGenerator.kt` (L276–L280), `SpherePoseRefiner.kt` (L204–L210) e `SpherePanoramaGenerator.swift` (L728–L735) usam projeção pinhole pura (`u = cx + fx * x / depth`).
   - Em lentes ultrawide (como visto em `panorama_edge60pro_uw.jpg`), a distorção radial residual nas bordas causa quebra de linhas retas, erro no Bundle Adjustment e triângulos pretos nos vértices de encontro entre 3 frames.

4. **Bug de Halo / Vazamento de Borda na Pirâmide Laplaciana**
   - Em `android/src/main/kotlin/com/example/sphere_360/SphereMultiBandBlender.kt` (L87–L125), cada nível da pirâmide é normalizado por `gV[l]` e zerado onde `v <= 1e-4f`. No cálculo da banda Laplaciana `r[i] - upR[i]`, `upsample(gR[l+1])` interpola com `0` fora da fronteira válida da imagem, enquanto `r[i]` é não-nulo na borda. Isso cria **picos artificiais de alta frequência nas bordas de cada foto**, gerando halos claros/escuros.
   - Além disso, `downsample` e `upsample` (`SphereMultiBandBlender.kt` L176–L240) aplicam clamp vertical nos polos e ignoram a métrica esférica ($\cos\phi$) e o cruzamento polar $(x + W/2) \bmod W$, gerando artefato de *pinch* no zênite/nadir.

5. **Degrau seco nas emendas causado por Color-Gated Feathering + Multi-Band em baixa resolução**
   - Em `android/src/main/kotlin/com/example/sphere_360/SphereReferencePanoramaGenerator.kt` (L790–L806), `gate = ((0.22f - diff) / 0.14f)` **desliga o blending** exatamente onde há diferença de exposição ou paralaxe — causa direta do degrau nítido no piso à esquerda de `panorama_reference_multiband.jpg`.
   - O `SphereMultiBandBlender` roda em `512×256` (quando `frames.size > 20`), e `applyMultiBandLowFrequencyCorrection` (`SphereReferencePanoramaGenerator.kt` L856–L957) ainda aplica mais um downsample para `256×128` para gerar um fator multiplicativo limitado a `[0.75, 1.33]`. Isso não substitui uma pirâmide Laplaciana real em 4K e não corrige gradientes de média frequência (vinheta, reflexos em pisos/tetos).

6. **Frames sem textura e componentes desconexos no Bundle Adjustment**
   - Em `android/src/main/kotlin/com/example/sphere_360/SpherePoseRefiner.kt` (L367–L390), frames com `degree[i] == 0` (céu, teto branco, parede lisa) são excluídos do estado otimizado (`varIdx[i] = -1`) e mantêm o quaternion cru do IMU, enquanto os frames vizinhos podem ser corrigidos em até `30°`. Isso gera rasgos geométricos abruptos.
   - Em componentes desconexos, cada componente é ancorado independentemente no `original[i]` sem propagar o drift relativo do IMU entre eles.

### Médios (Qualidade Fotométrica, Performance e Arquitetura)

7. **Captura Camera2 não aplica correção de vinheta/ruído na foto final**
   - Em `Camera2Controller.kt` (L167–L189), `applyPreviewQuality()` (que ativa `SHADING_MODE_HIGH_QUALITY`, `NOISE_REDUCTION_MODE_HIGH_QUALITY` e `EDGE_MODE_HIGH_QUALITY`) é chamada no preview, mas **omitida** na `TEMPLATE_STILL_CAPTURE`. Isso agrava o *color shading* / vinheta magenta nas bordas (visível perto das janelas em `panorama_edge60pro_uw.jpg`).
   - OIS/EIS também não são desabilitados na captura (OIS move o ponto principal $(c_x, c_y)$ frame a frame).
   - AE/AWB são travados cegamente no **primeiro frame** (`Camera2Controller.kt` L455–L473): se o usuário iniciar apontando para uma janela ou área escura, toda a esfera fica sub ou superexposta.

8. **Decodificação redundante (4× a 5× por frame) e I/O desperdiçado**
   - `SphereReferencePanoramaGenerator.kt` (L44–L57) decodifica todos os bitmaps completos só para ler dimensões/intrínsecos (em vez de `inJustDecodeBounds = true`), depois decodifica novamente no `SpherePoseRefiner`, no `project()`, no `composeHigh()` e **uma 5ª vez** no loop de revalidação (L813) porque `covered.all { it }` é quase sempre `false` devido ao nadir descoberto.
   - `SpherePostProcessingAgent.kt` (L117–L135) recebe apenas **1 candidato** em `SphereReferencePanoramaGenerator.kt` (L118–L134) e gera **5 cópias idênticas** do JPEG 4K em disco (`panorama_reference_pdi.jpg`, `post_processing/...`, `panorama.jpg`, `panorama_blend.jpg`, `panorama_max.jpg`).

9. **Sobrescrita incondicional do Nadir em espaço sRGB**
   - `android/src/main/kotlin/com/example/sphere_360/SphereNadirPatcher.kt` (L60–L96) pinta os últimos `16°` com uma cor chapada + vinheta de 12% mesmo quando há cobertura válida do chão, e interpola em sRGB não-linear (faixa cinza artificial visível na base de `panorama_edge60pro_uw.jpg`).

10. **Visualizador 360° sem projeção perspectiva e desalinhamento de convenção no Shader**
    - `lib/src/capture/presentation/widgets/sphere_panorama_viewer.dart` (L111–L135) apenas arrasta a equiretangular plana repetida 3× (distorcendo linhas retas e polos).
    - O shader existente (`shaders/sphere_panorama.frag` L24–L28) usa `heading = atan(global.x, global.y)` (`+Y` em `u = 0.5`), enquanto `SphereReferencePanoramaGenerator.kt` (L272–L273) mapeia `+X` em `u = 0.5` (`lon = PI - 2*PI*(x+0.5)/W`), criando uma defasagem de 90° em azimute se reutilizado diretamente.

11. **Código morto e desalinhamento de flags**
    - `SpherePanoramaGenerator.kt` (L89–L420, `generateLegacyInternal`), `SphereSeamComposer.kt` e `SphereCompositionStrategy.kt` não são mais executados no fluxo real.
    - `SpherePoseRefiner.kt` (L668–L674) ignora flags EXIF `FLIP_*`, `TRANSPOSE` e `TRANSVERSE`.

---

## 2. Engenharia de Melhorias (100% Local, Sem IA, Embasado na Literatura)

Para levar o produto ao padrão de mercado operando 100% offline no dispositivo, cada estágio deve ser atualizado conforme os métodos validados abaixo:

### Estágio 1 — Captura, Óptica e Modelo de Lente
- **Modelo Brown-Conrady completo ($k_1, k_2, k_3, p_1, p_2$)** (*Brown, 1966; Zhang, IEEE TPAMI 2000*):
  - Aplicar undistortion exata usando `LENS_DISTORTION` (Android API 28+) e `AVCameraCalibrationData.lensDistortionLookupTable` (iOS) antes de projetar os raios tanto no feature matching quanto no warping final.
  - Em `Camera2Controller.kt`, habilitar `SHADING_MODE_HIGH_QUALITY` e `NOISE_REDUCTION_MODE_HIGH_QUALITY` na `TEMPLATE_STILL_CAPTURE`, setar `DISTORTION_CORRECTION_MODE_HIGH_QUALITY` (quando disponível em API 28+) e desabilitar OIS/EIS durante a captura.
- **Normalização Radiométrica Física via Metadados EXIF/Camera2**:
  - Persistir `SENSOR_EXPOSURE_TIME` ($t_i$) e `SENSOR_SENSITIVITY` ($\text{ISO}_i$) por frame. Em espaço linear, a radiância relativa já parte normalizada por:
    $$I_{\text{rad}} \propto \frac{I_{\text{lin}}}{t_i \cdot \text{ISO}_i}$$
  - Isso permite não travar cegamente a exposição no 1º frame (evitando janelas estouradas ou ambientes escuros), mantendo o ajuste fotométrico matematicamente estável.
- **Planejador de Captura com Margem de Distorção Radial**:
  - Em `lib/src/capture/planning/spherical_capture_planner.dart`, reduzir o FOV efetivo útil nas bordas de lentes ultrawide (ex.: 5–8% de margem) e exigir cobertura mínima $\ge 2$ nos vértices entre anéis, eliminando na origem os triângulos pretos vistos em `panorama_edge60pro_uw.jpg`.

### Estágio 2 — Registro Geométrico e Bundle Adjustment Global
- **Features mais precisas que ORB em 512 px**:
  - ORB em `512 px` introduz erro de localização de ~0,15°–0,25° e falha em padrões repetitivos. Substituir por **AKAZE** (*Alcantarilla et al., BMVC 2013*) ou **RootSIFT** (*Lowe, IJCV 2004; Arandjelović & Zisserman, CVPR 2012*) em `1024–1280 px` (já presentes no `opencv:4.10.0`), combinados com **Spatial Grid Bucketing** (garantir keypoints distribuídos em toda a área de sobreposição).
- **2-Point RANSAC em $SO(3)$ + Verificação Probabilística**:
  - Rotação pura em $SO(3)$ tem 3 graus de liberdade e é determinada por apenas **2 pares de raios unitários** (reduzindo o custo exponencial do RANSAC de $p^3$ para $p^2$ em relação ao atual 3-point RANSAC).
  - Adotar o critério probabilístico de validação de par de **Brown & Lowe (IJCV 2007)**:
    $$n_{\text{inliers}} > \alpha + \beta n_{\text{matches}}$$
- **Bundle Adjustment Conjunto $(R_i, f, k_1, k_2)$ + Arestas Relativas de IMU**:
  - Otimizar **distância focal compartilhada $f$** (e opcionalmente $k_1, k_2$) junto com as rotações $R_i$ (*Brown & Lowe, IJCV 2007; Triggs et al., 1999; Szeliski, 2006*). Um erro de apenas 2–3% no FOV nominal acumula ~10° de erro de fechamento em 360°; com $f$ fixo, o BA não consegue fechar o loop sem entortar os frames.
  - Adicionar **fatores relativos de IMU** ($\Delta R_{i,i+1}^{\text{IMU}} = R_i^{\text{IMU},T} R_{i+1}^{\text{IMU}}$) com peso baixo no grafo de pose. Assim, frames sem textura (teto/céu) permanecem conectados ao grafo e acompanham suavemente a correção global, eliminando rasgos.
- **Automatic Straightening / Nivelamento Global do Horizonte**:
  - Estimar o vetor *up* global a partir do consenso do acelerômetro de **todos** os frames (e não ancorar a esfera inteira apenas no `original[0]`), aplicando a rotação de nivelamento final (*Brown & Lowe, IJCV 2007, Seção 5*).

### Estágio 3 — Correção Local de Paralaxe (Substituindo o Papel da IA)
Em captura handheld, a câmera gira em torno do pulso/corpo (não da pupila de entrada), gerando paralaxe real em móveis, monitores e rejuntes próximos (como visto em `panorama_reference_multiband.jpg`). Rotação pura em $SO(3)$ **matematicamente não resolve paralaxe**.
- **Solução consolidada em mercado (sem IA)**:
  1. **Alinhamento Elástico Local nas Bandas de Emenda via Optical Flow Denso** — **DIS Optical Flow** (*Kroeger et al., ECCV 2016*, já incluso no OpenCV 4.10 via `cv::DISOpticalFlow`): estima o campo de deslocamento residual $(dx, dy)$ exclusivamente numa faixa estreita ao redor da emenda entre os dois frames já alinhados globalmente, com regularização de suavidade (*smoothness*) e decaimento para zero fora da banda de sobreposição.
  2. Como alternativa/complemento estrutural: **Mesh-based Parallax-Tolerant Warping** — **APAP** (*Zaragoza et al., CVPR 2013*) ou **Content-Preserving Warps** (*Zhang & Liu, CVPR 2014*, *Parallax-Tolerant Image Stitching*), que deforma localmente uma malha regular preservando linhas retas e suavidade fora das regiões com paralaxe.

### Estágio 4 — Calibração Radiométrica Completa (Exposição + Vinheta + AWB)
- **Estimação Conjunta de Ganho + Vinheta Radial** (*Goldman, IEEE TPAMI 2010; Kim & Pollefeys, IEEE TPAMI 2008*):
  - Modelar cada pixel em espaço linear como:
    $$I_{\text{linear}}(x,y) = g_i \cdot V(r) \cdot L(\text{raio}), \quad V(r) = 1 + c_1 r^2 + c_2 r^4 + c_3 r^6$$
  - Resolver globalmente $(g_{i,R}, g_{i,G}, g_{i,B}, c_1, c_2, c_3)$ via mínimos quadrados robustos (IRLS / Huber) ponderados pela área de overlap. Isso remove de forma determinística as bandas escuras periódicas e o *color shading* nas bordas da ultrawide.

### Estágio 5 — Seam Finding Ótimo (Graph-Cut)
- Substituir o Dijkstra heurístico + ICM de 4 iterações por **Graph-Cut Min-Cut / Max-Flow** (*Boykov & Kolmogorov, IEEE TPAMI 2004; Kwatra et al., SIGGRAPH 2003; Agarwala et al., SIGGRAPH 2004*), minimizando a energia:
  $$E(L) = \sum_p D_p(L_p) + \sum_{(p,q)} V_{pq}(L_p, L_q)$$
  com custo de cor + gradiente (`COST_COLOR_GRAD`) e arestas periódicas em $x=0 \leftrightarrow x=W-1$.
- O OpenCV 4.10 já possui `cv::detail::GraphCutSeamFinder` (ou pode ser implementado em C++ com Boykov-Kolmogorov para suportar wrap esférico nativo). Graph-Cut encontra o corte ótimo global por par (via $\alpha$-expansion), desviando de pessoas, monitores e quinas com paralaxe sem serrilhado.

### Estágio 6 — Blending Real em Alta Resolução (4K/8K)
- **Multi-Band Blending verdadeiro em 4K** (*Burt & Adelson, ACM TOG 1983; Brown & Lowe, IJCV 2007*) — ou **Poisson / Gradient-Domain Blending** (*Pérez et al., SIGGRAPH 2003; Levin et al., ECCV 2004*):
  - Processar por **tiles/faixas horizontais com overlap** para manter o pico de RAM abaixo de 150 MB.
  - **Corrigir o bug de halo de borda** aplicando **extrapolação de borda (Push-Pull / Normalized Convolution, Knutsson & Westin 1993)** antes de construir a pirâmide Laplaciana de cada frame, eliminando a descontinuidade artificial com `0` fora da máscara válida.
  - Aplicar condições de contorno **esféricas reais**: wrap horizontal $(x \bmod W)$ e reflexão polar cruzada nos polos ($y < 0 \Rightarrow (-y-1, (x + W/2) \bmod W)$).
  - **Remover o `color-gated feathering`**: com Graph-Cut + alinhamento local + Multi-Band real em 4K, não há necessidade de desligar o blend na fronteira, eliminando os degraus secos.

### Estágio 7 — Reconstrução de Nadir e Micro-Buracos Sem IA
- Aplicar preenchimento **apenas onde `covered[p] == false`** (nunca sobrescrever chão válido capturado) ou quando o usuário optar por remover o tripé/operador.
- **Projeção Gnomônica / Estereográfica Tangente ao Polo Sul (Nadir)**:
  - Projetar a calota inferior (ex.: os últimos 25°–30°) para um disco planar tangente ao nadir (onde ladrilhos, madeira e texturas de piso voltam a ser retilíneos e isotrópicos).
  - Aplicar **Exemplar-Based Inpainting / PatchMatch** (*Criminisi et al., IEEE TIP 2004; Barnes et al., SIGGRAPH 2009*) ou **Fast Marching Inpainting** (*Telea, JGT 2004* — `cv::inpaint(..., INPAINT_TELEA)`) nesse disco planar, e reprojetar de volta para a equiretangular.

---

## 3. Arquitetura de Produto e Remoção da IA

### Unificação Nativa (Android + iOS)
Manter dois motores de visão computacional separados em Kotlin e Swift gera divergência de qualidade, bugs duplicados e alto custo de manutenção.
- **Recomendação**: Extrair o motor de stitching para uma **biblioteca C++17 única** (compartilhada via **JNI no Android** e **Objective-C++ no iOS**, ou via `dart:ffi`), usando OpenCV 4.10 (Core, Imgproc, Features2d, Calib3d, Video/DIS) + Eigen/Ceres (ou solver LM/Cholesky próprio em C++ com NEON).
- **Benefícios diretos**:
  - 100% de paridade matemática e visual entre Android e iOS.
  - Redução de 5×–10× no tempo de stitching (SIMD/NEON + zero GC pauses + streaming tile-based com < 150 MB de RAM).
  - Unificação do `EventChannel("sphere_360/progress")` em ambas as plataformas.

### Visualizador 360° em GPU
- Substituir a renderização 2D plana em `lib/src/capture/presentation/widgets/sphere_panorama_viewer.dart` por projeção perspectiva real via `FragmentShader` usando `shaders/sphere_panorama.frag`, corrigindo a convenção de azimute (`lon = atan(global.y, global.x)` / `u = fract(0.5 - lon / (2.0 * PI))`) para coincidir exatamente com o gerador.

### Checklist de Remoção Completa do Código de IA
- Remover diretório `backend/`.
- Remover `lib/src/capture/services/sphere_ai_enhancement_service.dart`.
- Remover `lib/src/capture/models/sphere_ai_enhancement_result.dart`.
- Remover `lib/src/capture/domain/use_cases/enhance_sphere_panorama.dart` e `lib/src/capture/domain/use_cases/discard_sphere_enhancement.dart`.
- Remover exports correspondentes em `lib/sphere_360.dart` e métodos em `lib/src/capture/data/repositories/sphere_gallery_repository_impl.dart` / `sphere_gallery_repository.dart`.
- Remover o método nativo `resizeJpeg` de `Sphere360Plugin.kt` (L172–L214) e `Sphere360Plugin.swift` (L52–L53).
- Remover código morto (`generateLegacyInternal` em `SpherePanoramaGenerator.kt`, `SphereSeamComposer.kt`, `SphereCompositionStrategy.kt` e `SpherePostProcessingAgent.kt` de candidato único).

---

## 4. Roadmap Sugerido por Impacto

| Fase | Foco | Impacto no Produto |
| :--- | :--- | :--- |
| **Fase 1 (Quick Wins + Bugfixes)** | Corrigir guards de API 28 (`CameraOpticsReader`/`Camera2Controller`), aplicar `SHADING_MODE_HIGH_QUALITY` na captura still, aplicar Brown-Conrady undistortion, corrigir bug de halo no `SphereMultiBandBlender`, eliminar decodificação 5× e cópias redundantes, corrigir OOM do iOS, remover código de IA. | Estabilidade em produção, fim dos triângulos/distorções ultrawide e redução drástica de tempo/RAM. |
| **Fase 2 (Qualidade Fotométrica & Emendas)** | Calibração conjunta de vinheta + exposição (Goldman 2010), Graph-Cut Seam Finder com wrap $360^\circ$, Multi-Band Blending verdadeiro em 4K por tiles, inpainting gnomônico no nadir apenas em áreas descobertas. | Elimina degraus de cor no piso/teto e substitui o patch cinza do nadir por reconstrução natural. |
| **Fase 3 (Alinhamento & Paralaxe)** | Migrar para AKAZE/RootSIFT + 2-pt RANSAC + BA conjunto $(R_i, f, k_1, k_2)$ com arestas relativas de IMU + alinhamento local elástico (DIS Optical Flow nas bandas de emenda) + nivelamento global do horizonte. | Resolve paralaxe de objetos próximos e fechamento perfeito de loop 360° sem IA. |
| **Fase 4 (Escala Comercial)** | Core C++17 compartilhado (Android + iOS) + visualizador 360° perspectiva em GPU. | Paridade total Android/iOS, performance nativa e experiência final de prateleira. |

---

## 5. Referências Científicas Citadas

1. **Brown, D. C. (1966).** *Decentering distortion of lenses.* Photogrammetric Engineering, 32(3), 444–462.
2. **Zhang, Z. (2000).** *A flexible new technique for camera calibration.* IEEE TPAMI, 22(11), 1330–1334.
3. **Burt, P. J., & Adelson, E. H. (1983).** *A multiresolution spline with application to image mosaics.* ACM Transactions on Graphics (TOG), 2(4), 217–236.
4. **Brown, M., & Lowe, D. G. (2007).** *Automatic panoramic image stitching using invariant features.* International Journal of Computer Vision (IJCV), 74(1), 59–73.
5. **Szeliski, R. (2006).** *Image alignment and stitching: A tutorial.* Foundations and Trends in Computer Graphics and Vision, 2(1), 1–104.
6. **Triggs, B., et al. (1999).** *Bundle adjustment — a modern synthesis.* International Workshop on Vision Algorithms, 298–372.
7. **Lowe, D. G. (2004).** *Distinctive image features from scale-invariant keypoints.* IJCV, 60(2), 91–110.
8. **Arandjelović, R., & Zisserman, A. (2012).** *Three things everyone should know to improve object retrieval (RootSIFT).* IEEE CVPR 2012.
9. **Alcantarilla, P. F., Nuevo, J., & Bartoli, A. (2013).** *Fast explicit diffusion for accelerated features in nonlinear scale spaces (AKAZE).* BMVC 2013.
10. **Zaragoza, J., Chin, T. J., Brown, M. S., & Suter, D. (2013).** *As-projective-as-possible image stitching with moving DLT (APAP).* IEEE CVPR 2013.
11. **Zhang, F., & Liu, F. (2014).** *Parallax-tolerant image stitching.* IEEE CVPR 2014.
12. **Kroeger, T., Timofte, R., Dai, D., & Van Gool, L. (2016).** *Fast optical flow using dense inverse search (DIS).* ECCV 2016.
13. **Goldman, D. B. (2010).** *Vignette and exposure calibration and compensation.* IEEE TPAMI, 32(12), 2276–2288.
14. **Kim, S. J., & Pollefeys, M. (2008).** *Robust radiometric calibration and vignetting correction.* IEEE TPAMI, 30(4), 562–576.
15. **Boykov, Y., & Kolmogorov, V. (2004).** *An experimental comparison of min-cut/max-flow algorithms for energy minimization in vision.* IEEE TPAMI, 26(9), 1124–1137.
16. **Kwatra, V., Schödl, A., Essa, I., Turk, G., & Bobick, A. (2003).** *Graphcut textures: Image and video synthesis using graph cuts.* ACM SIGGRAPH 2003.
17. **Agarwala, A., et al. (2004).** *Interactive digital photomontage.* ACM SIGGRAPH 2004.
18. **Pérez, P., Gangnet, M., & Blake, A. (2003).** *Poisson image editing.* ACM SIGGRAPH 2003.
19. **Levin, A., Zomet, A., Peleg, S., & Weiss, Y. (2004).** *Seamless image stitching in the gradient domain.* ECCV 2004.
20. **Knutsson, H., & Westin, C.-F. (1993).** *Normalized and differential convolution.* IEEE CVPR 1993.
21. **Criminisi, A., Pérez, P., & Toyama, K. (2004).** *Region filling and object removal by exemplar-based image inpainting.* IEEE TIP, 13(9), 1200–1212.
22. **Barnes, C., Shechtman, E., Finkelstein, A., & Goldman, D. B. (2009).** *PatchMatch: A randomized correspondence algorithm for structural image editing.* ACM SIGGRAPH 2009.
23. **Telea, A. (2004).** *An image inpainting technique based on the fast marching method.* Journal of Graphics Tools, 9(1), 23–34.
