# Sphere360 — Pipeline de Captura Espacial 360° e Exportação Equiretangular 2K com IA

Plugin **Flutter** para captura espacial guiada em **360° × 180°** em smartphones com sensores IMU (inspirado no fluxo **Teleport 360**). O motor guia o usuário por pontos em uma esfera virtual, dispara capturas automáticas com trava de exposição/foco e controle de estabilidade, registra os metadados de pose de cada quadro e exporta panoramas equiretangulares **2:1 em 2K (`2048×1024`)**.

## Destaques da arquitetura

* **Captura espacial guiada:** rastreamento por quaternions, malha de alvos e auto-disparo anti-tremor.
* **Costura (*stitching*):** processamento local em `Isolate` (ex.: `opencv_dart`) ou delegação remota via backend.
* **Edição com IA:** *inpainting*/edição seletiva em recortes retilíneos desacoplados da esfera.
* **Visualização 3D:** navegação interativa respeitando o teto seguro de textura **2K (`2048×1024`)**.

---

## 1. Visão Geral & Objetivos

Capturar ambientes reais em 360° diretamente em smartphones apresenta quatro desafios críticos de engenharia:

1. **Travamento da UI (*capture stutter*)**: chamadas síncronas de `takePicture()`, cópia/recodificação de JPEG e serialização de JSON na *main isolate* congelam o preview da câmera, atrasam a leitura do giroscópio e causam saltos visuais no HUD.
2. **Singularidade de ângulos de Euler (*gimbal lock*)**: rastrear a orientação da câmera usando apenas `yaw/pitch/roll` gera instabilidade severa no zênite (`+90°`) e no nadir (`-90°`), dificultando a captura de teto e chão.
3. **Variação fotométrica e de foco entre quadros**: sem travar exposição e foco após o primeiro disparo, o céu, janelas e paredes mudam de luminância e nitidez entre frames adjacentes, criando costuras visíveis.
4. **Distorção de IA em projeção equiretangular**: aplicar modelos generativos diretamente sobre toda a imagem 2:1 distorce os polos e tende a quebrar a continuidade horizontal entre as bordas `u = 0` e `u = W`.

### Objetivos do Pipeline
- **Captura fluida a 60 FPS no HUD**: `CustomPainter` dirigido por `ValueListenable` e persistência de frames + `session_metadata.json` em `Isolate` dedicado (`CapturePersistenceIsolate`).
- **Precisão espacial livre de *gimbal lock***: fusão IMU em quaternions unitários `(x, y, z, w)` via `Rotation Vector` nativo (Android/iOS) com fallback automático para `dchs_motion_sensors`, e cálculo angular por produto escalar 3D (`vector_math`).
- **Auto-shutter rigoroso**: disparo automático apenas quando o erro angular `α < 2,5°` **e** a velocidade angular está abaixo do limiar de estabilidade.
- **Consistência óptica**: seleção da lente traseira mais aberta (*ultra-wide*) exposta pelo plugin e trava segura de `ExposureMode.locked` + `FocusMode.locked` após o 1º disparo.
- **Processamento híbrido 2K (`2048×1024`)**: suporte a costura local em `Isolate` (com delegate opcional para `opencv_dart` e projetor esférico nativo em Dart) e upload multipart (`frames` + `session_metadata.json`) para backend remoto.
- **Edição por IA desacoplada**: extração de viewports retilíneos ou faces de cubemap, edição por IA sem distorção esférica e *blend-back* com suavização (*feathering*) na esfera 2:1.

---

## 2. Arquitetura do Sistema

### Fluxograma de Arquitetura

```mermaid
flowchart TD
    A["Sensores IMU (Rotation Vector + Gyro / dchs_motion_sensors)"] --> B["ImuSensorFusionService (Quaternions Unitários + Velocidade Angular)"]
    B --> C["SpatialCaptureController (SphericalGrid 0°, ±45°, ±90° + AutoShutter α < 2,5°)"]
    C --> D["SpatialHudPainter (CustomPainter 60 FPS via ValueListenable)"]
    C --> E["Câmera Mais Aberta (FlutterCameraBackend / Camera2 + Trava AE/AF após Foto #1)"]
    E --> F["CapturePersistenceIsolate (Cópia/JPEG + session_metadata.json atômico)"]
    F --> G{"Modo de Stitching"}
    G -->|Local em Isolate| H["ProcessingIsolate (opencv_dart opcional ou Projetor Esférico 2:1)"]
    G -->|Backend Remoto| I["EquirectangularStitchingService (Upload Multipart frames + session_metadata.json)"]
    H --> J["Panorama Equiretangular 2K (2048×1024)"]
    I --> J
    J --> K["RectilinearAiEditService (Extração Retilínea / Cubemap -> IA -> Blend-Back 2:1)"]
    K --> L["EquirectangularPanoramaViewer (panorama_viewer ^3.0.0 com Teto 2048×1024)"]
    J --> L
```

### Estrutura de Camadas em `lib/`

```text
lib/
├── sphere_360.dart                                        # Ponto de entrada público (exports)
├── core/
│   ├── math/
│   │   ├── quaternion_math.dart                           # Quaternions unitários, produto escalar 3D e projeção 2:1
│   │   └── spherical_grid.dart                            # Grade esférica (0°, ±45°, ±90°) e busca de nó mais próximo
│   └── isolates/
│       ├── capture_persistence_isolate.dart               # Fila serial em Isolate para JPEG e session_metadata.json
│       └── processing_isolate.dart                        # Stitching local (opencv_dart opcional), extração retilínea e blend-back
├── features/
│   ├── capture/
│   │   ├── models/session_metadata.dart                   # Contrato fortemente tipado de session_metadata.json
│   │   ├── services/imu_sensor_fusion_service.dart        # Fusão IMU (Rotation Vector + fallback dchs_motion_sensors)
│   │   ├── controllers/spatial_capture_controller.dart    # Auto-shutter, seleção de lente, trava AE/AF e fila de gravação
│   │   └── presentation/spatial_hud_painter.dart          # HUD CustomPainter sem gimbal lock dirigido por ValueNotifier
│   ├── processing/
│   │   ├── models/stitching_models.dart                   # Configurações 2K e resultados de costura / edição IA
│   │   ├── services/equirectangular_stitching_service.dart# Orquestrador local (Isolate) e upload multipart remoto
│   │   └── services/rectilinear_ai_edit_service.dart      # Extração retilínea/cubemap, chamada IA e blend-back na esfera
│   └── viewer/
│       └── presentation/equirectangular_panorama_viewer.dart # Visualizador 3D panorama_viewer ^3.0.0 com teto 2048×1024
└── src/                                                   # Infraestrutura nativa do plugin (Camera2, CameraX, Android/iOS)
    ├── camera/
    ├── capture/
    ├── logging/
    └── orientation/
```

### Contrato de `session_metadata.json`

Gravado atomicamente (`.tmp` → `rename`) fora da thread principal em `<sessionDir>/session_metadata.json`:

```json
{
  "sessionId": "1734891234567_a1b2c3",
  "createdAtMs": 1734891234567,
  "cameraId": "2",
  "lensLabel": "Ultrawide",
  "targetWidth": 2048,
  "targetHeight": 1024,
  "exposureLocked": true,
  "focusLocked": true,
  "frames": [
    {
      "id": "ring_0_0",
      "filePath": "/data/user/0/.../sphere_360/sessions/1734891234567_a1b2c3/frame_001.jpg",
      "yawRad": 0.0124,
      "pitchRad": -0.0081,
      "rollRad": 0.0032,
      "quaternion": {
        "x": 0.0016,
        "y": -0.0040,
        "z": 0.0062,
        "w": 0.9999
      },
      "fov": {
        "horizontalDeg": 95.4,
        "verticalDeg": 74.2
      },
      "timestampMs": 1734891235120
    }
  ]
}
```

> **Compatibilidade retroativa**: `SphereSessionStore.saveSession` continua gravando `session.json` para os stitchers nativos Android/iOS já existentes e passa a gravar simultaneamente `session_metadata.json` em `Isolate`.

---

## 3. Matemática Espacial

### 3.1 Quaternions vs. Ângulos de Euler
Ângulos de Euler (`yaw`, `pitch`, `roll`) sofrem **gimbal lock** quando `|pitch| → 90°` (zênite e nadir): os eixos de `yaw` e `roll` alinham-se, produzindo saltos de `±180°` e perda de um grau de liberdade.

No Sphere360:
- Toda a orientação em tempo real é representada como um **quaternion unitário** `q = (x, y, z, w)` com `||q|| = 1`, obtido via `TYPE_ROTATION_VECTOR` (Android), `CMMotionManager.attitude.quaternion` (iOS) ou matriz de rotação de `dchs_motion_sensors`.
- O vetor óptico da câmera traseira (`eixo local -Z`) no referencial do mundo é calculado diretamente por rotação de quaternion:

```text
v_cam = normalize(q * (0, 0, -1) * q⁻¹)
```

- Os campos `yawRad`, `pitchRad` e `rollRad` são derivados de `q` **apenas** no momento de exportar o `session_metadata.json`, nunca para guiar o HUD ou o auto-shutter.

### 3.2 Grade Esférica (`0°`, `±45°`, `±90°`)
A classe `SphericalGrid.standardRings()` gera 5 faixas de latitude inspiradas no Teleport 360:
- **Equador (`0°`)**: 8 alvos espaçados a cada `45°` de azimute.
- **Anel superior (`+45°`)**: 6 alvos espaçados a cada `60°` (com defasagem de fase `0,5` passo para melhorar sobreposição).
- **Anel inferior (`-45°`)**: 6 alvos espaçados a cada `60°` (defasagem de fase `0,5`).
- **Zênite (`+90°`)** e **Nadir (`-90°`)**: 2 alvos polares dedicados.

Cada nó `(θ, φ)` (azimute `θ ∈ [-π, π]`, elevação `φ ∈ [-π/2, π/2]`) é pré-convertido em vetor unitário 3D:

```text
v_target = ( cos(φ) * sin(θ),  cos(φ) * cos(θ),  sin(φ) )
```

### 3.3 Critério de Auto-Shutter
A distância angular real `α` entre o eixo óptico atual `v_cam` e o alvo esférico `v_target` é obtida pelo produto escalar 3D (totalmente invariante nos polos):

```text
α = arccos( clamp( dot(v_cam, v_target), -1.0, 1.0 ) )
```

O `AutoShutterEvaluator` libera o disparo automático **somente** quando todas as condições são satisfeitas simultaneamente:
1. `α < 2,5°` (`0,0436 rad`);
2. Velocidade angular `ω ≤ 6,0 °/s` (`≈ 0,105 rad/s`), evitando *motion blur* e defasagem entre timestamp do IMU e exposição;
3. Estabilidade sustentada por janela mínima configurável (`160 ms` por padrão) e fora do intervalo de *cooldown* (`450 ms`).

### 3.4 Mapeamento Equiretangular 2:1 (`2048×1024`)
Para projeção direta de coordenadas esféricas `(θ, φ)` em uma imagem equiretangular de largura `W` e altura `H` (razão exata `2:1`, padrão `W = 2048`, `H = 1024`):

```text
u = ((θ + π) / (2 * π)) * W
v = ((π / 2 - φ) / π) * H
```

E sua inversa (usada no projetor esférico em `ProcessingIsolate` e no *blend-back* retilíneo):

```text
θ = (u / W) * 2 * π - π
φ = π / 2 - (v / H) * π
```

Na extração de viewports retilíneos / cubemap, a amostragem bilinear usa **wrap horizontal periódico** (`u mod W`), eliminando emendas na costura entre `θ = -π` e `θ = +π`.

---

## 4. Stack de Pacotes Flutter & Serviços de IA

| Camada | Pacote / Serviço | Versão / Contrato | Papel no Pipeline | Pontos de Atenção |
| :--- | :--- | :--- | :--- | :--- |
| **Câmera** | `camera` (+ Camera2 nativo) | `^0.12.2` | Preview ao vivo, seleção da lente traseira mais aberta e disparo JPEG | Em Android/CameraX, `setExposureMode(ExposureMode.locked)` e `setFocusMode(FocusMode.locked)` podem lançar `CameraException`/`PlatformException` dependendo da HAL; cada trava é isolada em `CameraOpticalGuard` após o 1º disparo. |
| **IMU / Sensores** | `dchs_motion_sensors` + canal nativo | `^3.0.0` | Leitura de orientação fundida e giroscópio (`rad/s`) | `AbsoluteOrientationEvent` do `dchs_motion_sensors` expõe ângulos de Euler; por isso o `ImuSensorFusionService` prioriza o `Rotation Vector` nativo em quaternion e, no fallback `dchs_motion_sensors`, converte `getRotationMatrix(acc, mag)` para `Quaternion` unitário. |
| **Álgebra 3D** | `vector_math` | `^2.4.4` | `Quaternion`, `Vector3`, `Matrix3` em precisão `Float64` (`vector_math_64.dart`) | Sempre normalizar quaternions após interpolação ou desserialização para evitar deriva de escala em rotações sucessivas. |
| **Manipulação de Imagem em Isolate** | `image` | `^4.5.4` | Decodificação/codificação JPEG, projeção esférica, extração retilínea e *blend-back* em `Isolate.run` | `dart:ui` não opera em isolates puros de background; `package:image` permite processamento 100% fora da UI thread, exigindo cuidado com alocação de RAM (limitar resolução intermediária). |
| **Stitching Local (Opcional)** | `opencv_dart` (via `OpenCvLocalStitchRunner`) | Delegate plugável | Costura local acelerada por OpenCV (`cv.Stitcher`) dentro de `Isolate` | Binários nativos aumentam o tamanho do APK/IPA e o pico de memória; o serviço aceita o delegate de forma opcional e mantém projetor esférico em Dart + upload remoto como alternativas leves. |
| **Visualizador 3D** | `panorama_viewer` | `^3.0.0` | Renderização esférica interativa com toque, pinça e giroscópio | Texturas 4K/8K causam OOM ou falha de GPU em celulares intermediários; `EquirectangularPanoramaViewer` aplica `ResizeImage.resizeIfNeeded(2048, 1024, provider)` por padrão. |
| **Edição por IA** | `RectilinearAiEditService` + Backend HTTP (`backend/server.py`) | Multipart HTTP / OpenAI / BFL | Limpeza de nadir, harmonização de cor/exposição e reparo de costuras | Evite enviar o equiretangular bruto para edições locais: extraia viewports retilíneos (ou faces de cubemap 90°), edite na projeção plana sem distorção e faça *blend-back* com margem suave (`featherFraction = 0.12`). Nunca embutir chaves de API no app cliente. |

---

## 5. Fluxo Ponta a Ponta (6 Etapas)

1. **Inicialização Óptica e Calibração IMU**
   O app solicita permissão de câmera, identifica a lente traseira de maior campo de visão horizontal (`CameraOpticalGuard.selectWidestBackCamera` / `SphereCameraDiscoveryService`) e inicia o stream de quaternions + velocidade angular (`ImuSensorFusionService`).
2. **Geração da Grade Esférica e HUD 60 FPS**
   `SphericalGrid.standardRings()` cria os anéis em `0°`, `+45°`, `-45°`, `+90°` e `-90°`. O `SpatialHudPainter` projeta os vetores 3D no plano da câmera via `q⁻¹ · v_target`, atualizando a mira e a seta direcional via `ValueListenable` sem reconstruir a árvore de widgets.
3. **Auto-Shutter Guiado e Trava Óptica (Foto #1)**
   Quando o usuário centraliza um nó (`α < 2,5°`) e estabiliza o aparelho (`ω ≤ 6,0°/s` por `160 ms`), o `SpatialCaptureController` dispara a captura. Imediatamente após o primeiro clique, `CameraOpticalGuard.lockExposureAndFocus` aplica `ExposureMode.locked` e `FocusMode.locked` com proteção independente contra falhas da HAL Android.
4. **Persistência Assíncrona em `Isolate`**
   Cada frame capturado entra na fila serial do `CapturePersistenceIsolate`, que copia/reencoda o JPEG e atualiza `session_metadata.json` atomicamente em segundo plano, mantendo o preview e o stream do giroscópio sem *stutter*.
5. **Costura Equiretangular 2K (`2048×1024`)**
   Ao finalizar a sessão, `EquirectangularStitchingService` executa o stitching:
   - **Modo local (`localIsolate`)**: utiliza `OpenCvLocalStitchRunner` (`opencv_dart`) quando fornecido ou o projetor esférico 2:1 em Dart dentro de `ProcessingIsolate`.
   - **Modo remoto (`remoteBackend`)**: envia todos os JPEGs + `session_metadata.json` em multipart HTTP para costura em servidor e salva a exportação `2048×1024`.
6. **Edição Seletiva por IA (Retilínea) e Visualização 3D**
   Opcionalmente, `RectilinearAiEditService` extrai viewports retilíneos (como o nadir em `pitch = -π/2` ou faces de cubemap `90°`), envia ao backend de IA e realiza o *blend-back* com suavização cossenoidal na esfera 2:1. Por fim, `EquirectangularPanoramaViewer` (`panorama_viewer ^3.0.0`) renderiza o resultado em 3D respeitando o teto de textura `2048×1024`.

---

## 6. Recomendações de Hardware e Configurações de Captura

| Componente / Parâmetro | Mínimo Suportado | Recomendado para Produção | Justificativa Técnica |
| :--- | :--- | :--- | :--- |
| **Câmera Principal (Wide ~24–28mm)** | **12 MP** (FOV H ≥ 65°) | **12 MP – 50 MP** com captura em modo *binning* 12 MP (4:3) | Sensores de 48/50/200 MP com *pixel binning* para 12 MP oferecem menor ruído em ambientes internos e tempo de captura rápido; usar resolução nativa acima de 12 MP por frame aumenta muito latência de I/O sem ganho perceptível no panorama 2K. |
| **Câmera Ultra-Wide (~13–16mm)** | **8 MP** (FOV H ≥ 95°) | **12 MP – 48 MP** com autofoco / correção de distorção | Maior FOV reduz o número de fotos necessárias (de ~26 para ~16–22 frames), diminuindo erros de paralaxe e costuras; preferir sensores ≥ 12 MP para evitar perda de nitidez nas bordas. |
| **Sensores IMU** | Acelerômetro + Giroscópio físico (`TYPE_GAME_ROTATION_VECTOR`) | **IMU 6-eixos + Magnetômetro** (`TYPE_ROTATION_VECTOR` / `CMMotionManager` ≥ 60 Hz) | Sem giroscópio físico (apenas acelerômetro + magnetômetro), o atraso e o ruído inviabilizam o critério `α < 2,5°` e degradam o alinhamento inicial. |
| **RAM** | **4 GB** | **6 GB – 8 GB+** | Decodificação simultânea de múltiplos frames em `Isolate` + textura OpenGL/Impeller de preview e stitching local pode exigir 300–600 MB de pico. |
| **Armazenamento Livre** | **500 MB** | **2 GB+** (UFS 2.2 / NVMe) | Uma sessão de 22 frames JPEG (2–4 MB/frame) + artefatos intermediários e panorama final consome ~60–120 MB por captura. |
| **Teto de Textura no Viewer** | **2048 × 1024** (`2K`, 2:1) | **2048 × 1024** padrão (opcional `4096 × 2048` apenas em flagships com ≥ 8 GB RAM) | Uma textura RGBA `2048×1024` ocupa ~8 MB na GPU e roda suavemente em qualquer dispositivo Android/iOS; `4096×2048` quadruplica o consumo (~32 MB) e excede limites de textura de GPUs móveis antigas. |
| **Configurações de Captura** | `ResolutionPreset.high` ou `max`, JPEG 90%, `maxFrameLongEdge: 2048`, AE/AF travados após Foto #1, `α < 2,5°`, `ω ≤ 6°/s` | Ultra-wide em 4:3, `maxFrameLongEdge: 2048–2560`, JPEG 92%, AE/AF travados após Foto #1, giro sobre o ponto nodal da câmera (não do corpo) | Manter o celular próximo ao eixo óptico reduz paralaxe em ambientes internos; limitar a aresta longa dos frames a ~2048 px acelera a gravação em `Isolate`, reduz o payload de upload e preserva folga de sobreamostragem para saída final `2048×1024`. |

---

## 7. Documentos Complementares

- [ios/STITCHING.md](ios/STITCHING.md) — Auditoria e detalhes do compositor nativo iOS/Android.
- [backend/README.md](backend/README.md) — Configuração do backend local de aprimoramento por IA (`backend/server.py`).
