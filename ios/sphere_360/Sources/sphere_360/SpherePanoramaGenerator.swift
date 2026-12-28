import Foundation
import UIKit
import ImageIO
import UniformTypeIdentifiers
#if canImport(sphere_core)
import sphere_core
#endif

/// Offline port of the Android SphereReferencePanoramaGenerator pipeline backed
/// by the shared C++17 core (`sphere_core`): Graph-Cut α-expansion seams,
/// Goldman IRLS radial vignette, 5-level spherical Multi-Band Laplacian blending,
/// micro-hole fill, and gnomonic harmonic nadir reconstruction.
final class SpherePanoramaGenerator {
  struct Projection {
    var pixels: [UInt32]
    var valid: [UInt8]
    var score: [Float]
    var rSquared: [Float] = []
  }

  private struct Quaternion {
    var w: Double; var x: Double; var y: Double; var z: Double
    func normalized() -> Quaternion {
      let n = max(1e-12, sqrt(w * w + x * x + y * y + z * z))
      return Quaternion(w: w / n, x: x / n, y: y / n, z: z / n)
    }
    var conjugate: Quaternion { Quaternion(w: w, x: -x, y: -y, z: -z) }
    func multiply(_ o: Quaternion) -> Quaternion {
      Quaternion(
        w: w * o.w - x * o.x - y * o.y - z * o.z,
        x: w * o.x + x * o.w + y * o.z - z * o.y,
        y: w * o.y - x * o.z + y * o.w + z * o.x,
        z: w * o.z + x * o.y - y * o.x + z * o.w
      ).normalized()
    }
    func rotate(_ v: V3) -> V3 {
      let t = V3(x: 2 * (y * v.z - z * v.y), y: 2 * (z * v.x - x * v.z), z: 2 * (x * v.y - y * v.x))
      return V3(x: v.x + w * t.x + y * t.z - z * t.y, y: v.y + w * t.y + z * t.x - x * t.z, z: v.z + w * t.z + x * t.y - y * t.x)
    }
  }
  private struct V3 { var x: Double; var y: Double; var z: Double }
  private struct Intrinsics { var fx: Double; var fy: Double; var cx: Double; var cy: Double }
  private struct Frame { let url: URL; let width: Int; let height: Int; var q: Quaternion; var k: Intrinsics }
  private struct Raster { let width: Int; let height: Int; var rgba: [UInt8] }
  private struct SeamBand { let neighborLabel: [Int]; let neighborWeight: [Float] }

  private struct MinHeap {
    struct Entry { let pixel: Int; let label: Int; let cost: Float }
    private var storage: [Entry] = []
    var isEmpty: Bool { storage.isEmpty }

    mutating func push(_ entry: Entry) {
      storage.append(entry)
      var i = storage.count - 1
      while i > 0 {
        let parent = (i - 1) / 2
        if storage[i].cost < storage[parent].cost {
          storage.swapAt(i, parent)
          i = parent
        } else {
          break
        }
      }
    }

    mutating func pop() -> Entry? {
      guard !storage.isEmpty else { return nil }
      if storage.count == 1 { return storage.removeLast() }
      let top = storage[0]
      storage[0] = storage.removeLast()
      var i = 0
      let n = storage.count
      while true {
        let left = 2 * i + 1
        let right = left + 1
        var smallest = i
        if left < n && storage[left].cost < storage[smallest].cost { smallest = left }
        if right < n && storage[right].cost < storage[smallest].cost { smallest = right }
        if smallest == i { break }
        storage.swapAt(i, smallest)
        i = smallest
      }
      return top
    }
  }

  func generate(
    sessionDirectory: URL,
    requestedStrategy: String,
    requestedRefinement: String,
    progress: ((String, Double) -> Void)? = nil
  ) throws -> [String: Any] {
    let start = Date()
    progress?("reading_frames", 0.02)
    let manifestURL = sessionDirectory.appendingPathComponent("session.json")
    let manifestData = try Data(contentsOf: manifestURL)
    guard let manifest = try JSONSerialization.jsonObject(with: manifestData) as? [String: Any],
          let rawFrames = manifest["frames"] as? [[String: Any]] else {
      throw failure("session.json inválido ou sem frames.")
    }
    let calibration = manifest["cameraCalibration"] as? [String: Any]
    let fovH = (manifest["horizontalFov"] as? NSNumber)?.doubleValue ?? 0
    let fovV = (manifest["verticalFov"] as? NSNumber)?.doubleValue ?? 0
    guard fovH > 0, fovV > 0 else { throw failure("FOV horizontal/vertical ausente na sessão.") }

    var frames: [Frame] = []
    for raw in rawFrames {
      guard let pose = raw["orientation"] as? [String: Any],
            let w = (pose["w"] as? NSNumber)?.doubleValue,
            let x = (pose["x"] as? NSNumber)?.doubleValue,
            let y = (pose["y"] as? NSNumber)?.doubleValue,
            let z = (pose["z"] as? NSNumber)?.doubleValue,
            let path = raw["path"] as? String else { continue }
      let provided = URL(fileURLWithPath: path)
      let file = FileManager.default.fileExists(atPath: provided.path)
        ? provided : sessionDirectory.appendingPathComponent(provided.lastPathComponent)
      guard let (wImg, hImg) = imageDimensions(file) else { continue }
      let k = makeIntrinsics(calibration: calibration, imageURL: file, width: wImg, height: hImg, fovH: fovH, fovV: fovV)
      frames.append(Frame(url: file, width: wImg, height: hImg, q: Quaternion(w: w, x: x, y: y, z: z).normalized(), k: k))
    }
    guard !frames.isEmpty else { throw failure("Nenhuma fotografia válida com orientação sincronizada.") }

    let refinementRequested = requestedRefinement.uppercased() != "DISABLED"
    progress?("refining_pose", 0.04)
    let poseReport = refinePosesIfRequested(frames: &frames, requested: refinementRequested, requestedMode: requestedRefinement)

    let lowW = frames.count > 20 ? 512 : 1024
    let lowH = frames.count > 20 ? 256 : 512
    let seamRadius = frames.count > 20 ? 3 : 6
    let (labels, gains, vigC1, vigC2, seamBand, flowDx, flowDy, flowActive, mbR, mbG, mbB, overlaps): ([Int], [Double], Double, Double, SeamBand, [Float], [Float], Int, [Float], [Float], [Float], [UInt8]) = {
      var projections: [Projection] = []
      projections.reserveCapacity(frames.count)
      for (index, frame) in frames.enumerated() {
        autoreleasepool {
          if let raster = loadRaster(frame.url) {
            projections.append(project(frame, image: raster, width: lowW, height: lowH))
          } else {
            let n = lowW * lowH
            projections.append(Projection(
              pixels: [UInt32](repeating: 0, count: n),
              valid: [UInt8](repeating: 0, count: n),
              score: [Float](repeating: -1, count: n),
              rSquared: [Float](repeating: 0, count: n)
            ))
          }
        }
        progress?("projecting", 0.12 + 0.24 * Double(index + 1) / Double(frames.count))
      }
      progress?("optimizing_seams", 0.38)
      let seamLabelsResult = seamLabels(projections, width: lowW, height: lowH)
      let exposureGainsResult = exposureGains(projections)
      let (c1, c2) = estimateRadialVignette(projections, gains: exposureGainsResult)
      let bandResult = computeSeamBand(labels: seamLabelsResult, lowW: lowW, lowH: lowH, radius: seamRadius)

      // Alinhamento elástico local na faixa de emenda via Lucas-Kanade Piramidal (C++17 core).
      let n = lowW * lowH
      var priLuma = [UInt8](repeating: 0, count: n)
      var secLuma = [UInt8](repeating: 0, count: n)
      var inBandMask = [UInt8](repeating: 0, count: n)
      for p in 0..<n {
        let owner = seamLabelsResult[p]
        guard owner >= 0, owner < projections.count, projections[owner].valid[p] != 0 else { continue }
        let pVal = UInt8(min(255, max(0, Int(luma(projections[owner].pixels[p]) * exposureGainsResult[owner]))))
        priLuma[p] = pVal
        let neigh = bandResult.neighborLabel[p]
        if bandResult.neighborWeight[p] > 0 && neigh >= 0 && neigh < projections.count && projections[neigh].valid[p] != 0 {
          secLuma[p] = UInt8(min(255, max(0, Int(luma(projections[neigh].pixels[p]) * exposureGainsResult[neigh]))))
          inBandMask[p] = 1
        } else {
          secLuma[p] = pVal
        }
      }
      var fDx = [Float](repeating: 0, count: n)
      var fDy = [Float](repeating: 0, count: n)
      var fMean: Float = 0
      let fActive = Int(sphere_estimate_seam_flow(priLuma, secLuma, inBandMask, Int32(lowW), Int32(lowH), 5.0, &fDx, &fDy, &fMean))

      // 5-level Spherical Multi-Band Blending via shared C++17 core.
      var outMbR = [Float](repeating: 0, count: n)
      var outMbG = [Float](repeating: 0, count: n)
      var outMbB = [Float](repeating: 0, count: n)
      if let mbHandle = sphere_mb_create(Int32(lowW), Int32(lowH), 5) {
        var linR = [Float](repeating: 0, count: n)
        var linG = [Float](repeating: 0, count: n)
        var linB = [Float](repeating: 0, count: n)
        var seamW = [Float](repeating: 0, count: n)
        let vigNeutral = abs(c1) < 1e-3 && abs(c2) < 1e-3
        for i in projections.indices {
          let proj = projections[i]
          let g = Float(exposureGainsResult[i])
          for p in 0..<n {
            if proj.valid[p] != 0 {
              let c = proj.pixels[p]
              let r2 = Double(proj.rSquared[p])
              let vig: Float = vigNeutral ? 1.0 : Float(1.0 / min(1.12, max(0.68, 1.0 + c1 * r2 + c2 * r2 * r2)))
              linR[p] = min(1.0, max(0.0, Self.srgbToLinear[Int((c >> 16) & 255)] * g * vig))
              linG[p] = min(1.0, max(0.0, Self.srgbToLinear[Int((c >> 8) & 255)] * g * vig))
              linB[p] = min(1.0, max(0.0, Self.srgbToLinear[Int(c & 255)] * g * vig))
              seamW[p] = (seamLabelsResult[p] == i) ? 1.0 : 0.0
            } else {
              linR[p] = 0; linG[p] = 0; linB[p] = 0; seamW[p] = 0
            }
          }
          sphere_mb_feed(mbHandle, linR, linG, linB, proj.valid, seamW)
        }
        sphere_mb_blend(mbHandle, &outMbR, &outMbG, &outMbB)
        sphere_mb_destroy(mbHandle)
      }

      var overlapMap = [UInt8](repeating: 0, count: n)
      for p in seamLabelsResult.indices {
        var count = 0
        for projection in projections where projection.valid[p] != 0 { count += 1 }
        overlapMap[p] = UInt8(min(255, count * 64))
      }
      return (seamLabelsResult, exposureGainsResult, c1, c2, bandResult, fDx, fDy, fActive, outMbR, outMbG, outMbB, overlapMap)
    }()

    let width = 4096, height = 2048
    var output = [UInt32](repeating: 0, count: width * height)
    var covered = [UInt8](repeating: 0, count: width * height)
    var secondary = [UInt32](repeating: 0, count: width * height)
    var secondaryValid = [UInt8](repeating: 0, count: width * height)

    let lonCos = (0..<width).map { cos(Double.pi - 2.0 * Double.pi * (Double($0) + 0.5) / Double(width)) }
    let lonSin = (0..<width).map { sin(Double.pi - 2.0 * Double.pi * (Double($0) + 0.5) / Double(width)) }
    let latCos = (0..<height).map { cos(Double.pi / 2.0 - Double.pi * (Double($0) + 0.5) / Double(height)) }
    let latSin = (0..<height).map { sin(Double.pi / 2.0 - Double.pi * (Double($0) + 0.5) / Double(height)) }

    // Composição 4K sob demanda: decodifica 1 frame por vez dentro de autoreleasepool
    // para manter o pico de RAM baixo (~120 MB) e evitar Jetsam kill no iOS.
    for (i, frame) in frames.enumerated() {
      autoreleasepool {
        guard let raster = loadRaster(frame.url) else { return }
        let qConj = frame.q.conjugate
        let gain = gains[i]
        for y in 0..<height {
          let lowRow = min(lowH - 1, y * lowH / height) * lowW
          let outRow = y * width
          let cl = latCos[y]
          let sl = latSin[y]
          for x in 0..<width {
            let lp = lowRow + min(lowW - 1, x * lowW / width)
            let isPrimary = labels[lp] == i
            let isSecondary = seamBand.neighborLabel[lp] == i
            if !isPrimary && !isSecondary { continue }
            guard let color = sampleRay(
              frame, image: raster, qConj: qConj,
              vx: cl * lonCos[x], vy: cl * lonSin[x], vz: sl,
              gain: gain, vigC1: vigC1, vigC2: vigC2
            ) else {
              continue
            }
            let p = outRow + x
            if isPrimary {
              output[p] = color
              covered[p] = 255
            } else {
              secondary[p] = color
              secondaryValid[p] = 1
            }
          }
        }
      }
      progress?("composing", 0.45 + 0.40 * Double(i + 1) / Double(frames.count))
    }

    // Feathering em espaço linear na banda de emenda com alinhamento elástico (PyrLK).
    let flowScaleX = Float(width) / Float(lowW)
    let flowScaleY = Float(height) / Float(lowH)
    for y in 0..<height {
      let lowRow = min(lowH - 1, y * lowH / height) * lowW
      let outRow = y * width
      for x in 0..<width {
        let p = outRow + x
        if covered[p] == 0 || secondaryValid[p] == 0 { continue }
        let lp = lowRow + min(lowW - 1, x * lowW / width)
        let w = seamBand.neighborWeight[lp]
        if w <= 0 { continue }
        let primary = output[p]
        let sec = flowActive > 0
          ? sampleWarpedSecondary(
              secondary: secondary, secondaryValid: secondaryValid,
              width: width, height: height, x: x, y: y,
              dxHigh: flowDx[lp] * flowScaleX, dyHigh: flowDy[lp] * flowScaleY,
              fallback: secondary[p]
            )
          : secondary[p]
        let diff = Float(colorDistance(primary, sec))
        let gate = min(1.0, max(0.0, (0.22 - diff) / 0.14))
        let effectiveW = w * gate
        if effectiveW > 0 {
          let inv = 1.0 - effectiveW
          let rLin = Self.srgbToLinear[Int((primary >> 16) & 255)] * inv + Self.srgbToLinear[Int((sec >> 16) & 255)] * effectiveW
          let gLin = Self.srgbToLinear[Int((primary >> 8) & 255)] * inv + Self.srgbToLinear[Int((sec >> 8) & 255)] * effectiveW
          let bLin = Self.srgbToLinear[Int(primary & 255)] * inv + Self.srgbToLinear[Int(sec & 255)] * effectiveW
          output[p] = (Self.linearToSrgbByte(rLin) << 16) | (Self.linearToSrgbByte(gLin) << 8) | Self.linearToSrgbByte(bLin)
        }
      }
    }

    // Recombinação Multi-Band de baixa frequência em espaço linear (multiplicativa regularizada).
    applyMultiBandLowFrequencyCorrection(
      pixels: &output, covered: covered,
      width: width, height: height, lowW: lowW, lowH: lowH,
      mbR: mbR, mbG: mbG, mbB: mbB
    )

    // Preenchimento de micro-buracos e reconstrução gnomônica harmônica do nadir via C++17 core.
    var covMask01 = covered.map { $0 != 0 ? UInt8(1) : UInt8(0) }
    let microHolesFilled = Int(sphere_fill_micro_holes(&output, &covMask01, Int32(width), Int32(height)))
    let coverage = Double(covMask01.reduce(0) { $0 + ($1 == 0 ? 0 : 1) }) / Double(covMask01.count) * 100.0
    var nadirDeg: Double = 0.0
    let nadirPatched = Int(sphere_patch_nadir(&output, &covMask01, Int32(width), Int32(height), &nadirDeg))
    for p in covered.indices where covMask01[p] != 0 { covered[p] = 255 }

    progress?("exporting", 0.91)
    let jpg = try encodeJPEG(output, width: width, height: height, quality: 0.95)
    let finalURL = sessionDirectory.appendingPathComponent("panorama.jpg")
    try injectGPano(into: jpg, output: finalURL, width: width, height: height)
    try encodeGrayPNG(covered, width: width, height: height).write(to: sessionDirectory.appendingPathComponent("coverage_mask.png"), options: .atomic)
    try encodeGrayPNG(overlaps, width: lowW, height: lowH).write(to: sessionDirectory.appendingPathComponent("overlap_map.png"), options: .atomic)

    let coreVer = String(cString: sphere_core_version())
    let warnings: [String] = []
    let elapsed = Int(Date().timeIntervalSince(start) * 1000)
    let report: [String: Any] = [
      "method": "ios_shared_cpp17_core",
      "nativeCoreVersion": coreVer,
      "requestedComposition": requestedStrategy,
      "executedComposition": "GRAPHCUT_FLOW_VIGNETTE_MULTIBAND_NADIR_CPP17_4K",
      "photosProcessed": frames.count, "width": width, "height": height,
      "projectedPixelPercent": coverage, "uncoveredPixelPercent": 100.0 - coverage,
      "lowResolution": "\(lowW)x\(lowH)", "exposureGains": gains,
      "vignetteC1": vigC1, "vignetteC2": vigC2,
      "seamFlowApplied": flowActive > 0,
      "seamFlowActivePixels": flowActive,
      "microHolesFilled": microHolesFilled,
      "nadirPatchApplied": nadirPatched > 0,
      "nadirPatchDegrees": nadirDeg,
      "gpano": true, "offline": true, "processingTimeMs": elapsed,
      "pose_refinement": poseReport,
      "warnings": warnings,
    ]
    let reportURL = sessionDirectory.appendingPathComponent("panorama_report.json")
    let reportData = try JSONSerialization.data(withJSONObject: report, options: [.prettyPrinted, .sortedKeys])
    try reportData.write(to: reportURL, options: .atomic)
    progress?("complete", 1.0)
    return [
      "path": finalURL.path,
      "width": width, "height": height,
      "coveragePercent": coverage, "reportPath": reportURL.path, "warnings": warnings,
    ]
  }

  static func solveGlobalExposureGains(count: Int, pairLogRatios: [(Int, Int, Double)]) -> [Double] {
    if count <= 0 { return [] }
    if count == 1 || pairLogRatios.isEmpty { return [Double](repeating: 1.0, count: count) }
    var logGains = [Double](repeating: 0.0, count: count)
    for _ in 0..<24 {
      var sum = [Double](repeating: 0.0, count: count)
      var weight = [Double](repeating: 0.05, count: count)
      for (i, j, logRatio) in pairLogRatios {
        if i < 0 || i >= count || j < 0 || j >= count || i == j { continue }
        sum[j] += logGains[i] + logRatio
        weight[j] += 1.0
        sum[i] += logGains[j] - logRatio
        weight[i] += 1.0
      }
      for k in 0..<count {
        logGains[k] = sum[k] / weight[k]
      }
    }
    let median = logGains.sorted()[count / 2]
    return logGains.map { min(1.33, max(0.75, exp($0 - median))) }
  }

  func computeCoarseSeamLabels(_ projections: [Projection], width: Int, height: Int) -> [Int] {
    let count = width * height
    var labels = [Int](repeating: -1, count: count)
    guard !projections.isEmpty else { return labels }
    let gradients = projections.map { computeGradientMap($0, width: width, height: height) }
    var dist = [Float](repeating: Float.infinity, count: count)

    var disagreement = [Float](repeating: 0, count: count)
    for p in 0..<count {
      var firstColor: UInt32 = 0
      var hasFirst = false
      var maxDiff: Float = 0
      for i in projections.indices {
        if projections[i].valid[p] == 0 { continue }
        let c = projections[i].pixels[p]
        if !hasFirst {
          firstColor = c
          hasFirst = true
        } else {
          let d = Float(colorDistance(firstColor, c))
          if d > maxDiff { maxDiff = d }
        }
      }
      disagreement[p] = maxDiff
    }

    var queue = MinHeap()
    for i in projections.indices {
      let frame = projections[i]
      var seed = -1
      var bestScore: Float = -1
      for p in 0..<count {
        if frame.valid[p] != 0 && frame.score[p] > bestScore {
          bestScore = frame.score[p]
          seed = p
        }
      }
      if seed >= 0 {
        dist[seed] = 0
        labels[seed] = i
        queue.push(MinHeap.Entry(pixel: seed, label: i, cost: 0))
      }
    }

    while let current = queue.pop() {
      if current.cost > dist[current.pixel] { continue }
      let frame = projections[current.label]
      let gradMap = gradients[current.label]
      let p = current.pixel
      let x = p % width
      let y = p / width
      let n0 = y * width + (x == 0 ? width - 1 : x - 1)
      let n1 = y * width + (x == width - 1 ? 0 : x + 1)
      let n2 = max(0, y - 1) * width + x
      let n3 = min(height - 1, y + 1) * width + x
      for n in [n0, n1, n2, n3] {
        if n == p || frame.valid[n] == 0 { continue }
        let edgeActivity = 20.0 * disagreement[n] + 6.0 * gradMap[n]
        let step = (1.0 + 0.35 * (1.0 - frame.score[n])) / (1.0 + edgeActivity)
        let nextCost = current.cost + step
        if nextCost < dist[n] {
          dist[n] = nextCost
          labels[n] = current.label
          queue.push(MinHeap.Entry(pixel: n, label: current.label, cost: nextCost))
        }
      }
    }

    for p in 0..<count where labels[p] < 0 {
      var best = -1
      var bestScore: Float = -1
      for i in projections.indices where projections[i].valid[p] != 0 {
        if projections[i].score[p] > bestScore {
          best = i
          bestScore = projections[i].score[p]
        }
      }
      labels[p] = best
    }
    return labels
  }

  func refineSeamLabels(_ projections: [Projection], labels: inout [Int], width: Int, height: Int, iterations: Int) {
    let gradients = projections.map { computeGradientMap($0, width: width, height: height) }
    var candidates = [Int](repeating: -1, count: 5)
    for iter in 0..<iterations {
      let reverse = iter % 2 == 1
      let yIndices: [Int] = reverse ? Array((0..<height).reversed()) : Array(0..<height)
      let xIndices: [Int] = reverse ? Array((0..<width).reversed()) : Array(0..<width)
      for y in yIndices {
        let row = y * width
        let upRow = max(0, y - 1) * width
        let downRow = min(height - 1, y + 1) * width
        for x in xIndices {
          let p = row + x
          let current = labels[p]
          if current < 0 { continue }
          let p0 = row + (x == 0 ? width - 1 : x - 1)
          let p1 = row + (x == width - 1 ? 0 : x + 1)
          let p2 = upRow + x
          let p3 = downRow + x
          let n0 = labels[p0], n1 = labels[p1], n2 = labels[p2], n3 = labels[p3]
          if n0 == current && n1 == current && n2 == current && n3 == current { continue }

          var candidateCount = 0
          func addCandidate(_ id: Int) {
            if id < 0 || projections[id].valid[p] == 0 { return }
            for k in 0..<candidateCount where candidates[k] == id { return }
            candidates[candidateCount] = id
            candidateCount += 1
          }
          addCandidate(current); addCandidate(n0); addCandidate(n1); addCandidate(n2); addCandidate(n3)
          if candidateCount <= 1 { continue }

          var best = current
          var bestCost: Float = Float.infinity
          for c in 0..<candidateCount {
            let i = candidates[c]
            let frame = projections[i]
            let gradI = gradients[i][p]
            var cost: Float = (1.0 - frame.score[p]) * 0.22
            func neighborPenalty(_ neighborPixel: Int, _ n: Int) {
              if n >= 0 && n != i {
                let other = projections[n]
                let diffP: Float = other.valid[p] != 0 ? Float(colorDistance(frame.pixels[p], other.pixels[p])) : 0
                let diffQ: Float = (frame.valid[neighborPixel] != 0 && other.valid[neighborPixel] != 0)
                  ? Float(colorDistance(frame.pixels[neighborPixel], other.pixels[neighborPixel])) : diffP
                let gradP = gradI + (other.valid[p] != 0 ? gradients[n][p] : 0)
                let gradQ = (frame.valid[neighborPixel] != 0 ? gradients[i][neighborPixel] : gradI) +
                  (other.valid[neighborPixel] != 0 ? gradients[n][neighborPixel] : 0)
                cost += 0.18 + (diffP + diffQ) * 0.70 + (gradP + gradQ) * 0.325
              }
            }
            neighborPenalty(p0, n0)
            neighborPenalty(p1, n1)
            neighborPenalty(p2, n2)
            neighborPenalty(p3, n3)
            if cost < bestCost {
              bestCost = cost
              best = i
            }
          }
          labels[p] = best
        }
      }
    }
  }

  private func seamLabels(_ projections: [Projection], width: Int, height: Int) -> [Int] {
    let coarseW = max(16, width / 4)
    let coarseH = max(8, height / 4)
    let coarseProjections = projections.map { downsampleProjection($0, width: width, height: height, targetW: coarseW, targetH: coarseH) }
    var coarseLabels = computeCoarseSeamLabels(coarseProjections, width: coarseW, height: coarseH)

    // Otimização global Graph-Cut α-expansion com wrap 360° via núcleo C++17.
    let nf = coarseProjections.count
    let cCount = coarseW * coarseH
    if nf >= 2 && cCount > 0 {
      var flatPixels = [UInt32](repeating: 0, count: nf * cCount)
      var flatValid = [UInt8](repeating: 0, count: nf * cCount)
      var flatScore = [Float](repeating: -1, count: nf * cCount)
      var flatGrad = [Float](repeating: 0, count: nf * cCount)
      for f in 0..<nf {
        let off = f * cCount
        let proj = coarseProjections[f]
        let grad = computeGradientMap(proj, width: coarseW, height: coarseH)
        for p in 0..<cCount {
          flatPixels[off + p] = proj.pixels[p]
          flatValid[off + p] = proj.valid[p] != 0 ? 1 : 0
          flatScore[off + p] = proj.score[p]
          flatGrad[off + p] = grad[p]
        }
      }
      var labels32 = coarseLabels.map { Int32($0) }
      sphere_graph_cut_seams(
        Int32(nf), Int32(coarseW), Int32(coarseH),
        flatPixels, flatValid, flatScore, flatGrad,
        &labels32, 2
      )
      coarseLabels = labels32.map { Int($0) }
    }

    var labels = [Int](repeating: -1, count: width * height)
    for y in 0..<height {
      let cy = min(coarseH - 1, y * coarseH / height)
      let coarseRow = cy * coarseW
      let row = y * width
      for x in 0..<width {
        let p = row + x
        let candidate = coarseLabels[coarseRow + min(coarseW - 1, x * coarseW / width)]
        if candidate >= 0 && candidate < projections.count && projections[candidate].valid[p] != 0 {
          labels[p] = candidate
        } else {
          var best = -1
          var bestScore: Float = -1
          for i in projections.indices where projections[i].valid[p] != 0 {
            if projections[i].score[p] > bestScore {
              best = i
              bestScore = projections[i].score[p]
            }
          }
          labels[p] = best
        }
      }
    }
    refineSeamLabels(projections, labels: &labels, width: width, height: height, iterations: 4)
    return labels
  }

  private func downsampleProjection(_ source: Projection, width: Int, height: Int, targetW: Int, targetH: Int) -> Projection {
    let count = targetW * targetH
    var pixels = [UInt32](repeating: 0, count: count)
    var valid = [UInt8](repeating: 0, count: count)
    var score = [Float](repeating: -1, count: count)
    for ty in 0..<targetH {
      let sy = min(height - 1, (ty * height + height / 2) / targetH)
      let sRow = sy * width
      let tRow = ty * targetW
      for tx in 0..<targetW {
        let sx = min(width - 1, (tx * width + width / 2) / targetW)
        let sp = sRow + sx
        let tp = tRow + tx
        if source.valid[sp] != 0 {
          pixels[tp] = source.pixels[sp]
          valid[tp] = 1
          score[tp] = source.score[sp]
        }
      }
    }
    return Projection(pixels: pixels, valid: valid, score: score)
  }

  private func computeGradientMap(_ frame: Projection, width: Int, height: Int) -> [Float] {
    var grad = [Float](repeating: 0, count: width * height)
    for y in 0..<height {
      let row = y * width
      let upRow = max(0, y - 1) * width
      let downRow = min(height - 1, y + 1) * width
      for x in 0..<width {
        let p = row + x
        if frame.valid[p] == 0 { continue }
        let xl = row + (x == 0 ? width - 1 : x - 1)
        let xr = row + (x == width - 1 ? 0 : x + 1)
        let yu = upRow + x
        let yd = downRow + x
        let gx = (frame.valid[xl] != 0 && frame.valid[xr] != 0) ? abs(luma(frame.pixels[xr]) - luma(frame.pixels[xl])) : 0.0
        let gy = (frame.valid[yu] != 0 && frame.valid[yd] != 0) ? abs(luma(frame.pixels[yd]) - luma(frame.pixels[yu])) : 0.0
        grad[p] = min(1.0, max(0.0, Float((gx + gy) / 510.0)))
      }
    }
    return grad
  }

  private func computeSeamBand(labels: [Int], lowW: Int, lowH: Int, radius: Int) -> SeamBand {
    let count = lowW * lowH
    var neighbor = [Int](repeating: -1, count: count)
    var dist = [Int](repeating: radius + 1, count: count)
    for y in 0..<lowH {
      let row = y * lowW
      for x in 0..<lowW {
        let p = row + x
        let owner = labels[p]
        if owner < 0 { continue }
        let left = labels[row + (x == 0 ? lowW - 1 : x - 1)]
        let right = labels[row + (x == lowW - 1 ? 0 : x + 1)]
        let up = labels[max(0, y - 1) * lowW + x]
        let down = labels[min(lowH - 1, y + 1) * lowW + x]
        let other: Int
        if left >= 0 && left != owner { other = left }
        else if right >= 0 && right != owner { other = right }
        else if up >= 0 && up != owner { other = up }
        else if down >= 0 && down != owner { other = down }
        else { other = -1 }
        if other >= 0 {
          neighbor[p] = other
          dist[p] = 0
        }
      }
    }
    for _ in 0..<radius {
      for y in 0..<lowH {
        let row = y * lowW
        for x in 0..<lowW {
          let p = row + x
          let owner = labels[p]
          if owner < 0 || dist[p] == 0 { continue }
          let nLeft = row + (x == 0 ? lowW - 1 : x - 1)
          let nRight = row + (x == lowW - 1 ? 0 : x + 1)
          let nUp = max(0, y - 1) * lowW + x
          let nDown = min(lowH - 1, y + 1) * lowW + x
          var bestDist = dist[p]
          var bestNeighbor = neighbor[p]
          for cand in [nLeft, nRight, nUp, nDown] {
            if labels[cand] == owner && neighbor[cand] >= 0 && dist[cand] + 1 < bestDist {
              bestDist = dist[cand] + 1
              bestNeighbor = neighbor[cand]
            }
          }
          dist[p] = bestDist
          neighbor[p] = bestNeighbor
        }
      }
    }
    var weight = [Float](repeating: 0, count: count)
    let denom = Float(radius + 1)
    for p in 0..<count {
      let d = dist[p]
      if d <= radius && neighbor[p] >= 0 {
        let t = Float(d) / denom
        let smooth = 1.0 - t * t * (3.0 - 2.0 * t)
        weight[p] = 0.5 * smooth
      }
    }
    return SeamBand(neighborLabel: neighbor, neighborWeight: weight)
  }

  private func exposureGains(_ projections: [Projection]) -> [Double] {
    var pairLogRatios: [(Int, Int, Double)] = []
    for i in 0..<projections.count {
      let first = projections[i]
      for j in (i + 1)..<projections.count {
        let second = projections[j]
        var values: [Double] = []
        for p in stride(from: 0, to: first.valid.count, by: 7) where first.valid[p] != 0 && second.valid[p] != 0 {
          let aSrgb = luma(first.pixels[p])
          let bSrgb = luma(second.pixels[p])
          if (25.0...225.0).contains(aSrgb) && (25.0...225.0).contains(bSrgb) {
            let aLin = max(1e-5, linearLuma(first.pixels[p]))
            let bLin = max(1e-5, linearLuma(second.pixels[p]))
            values.append(log(aLin / bLin))
          }
        }
        if values.count >= 32 {
          values.sort()
          pairLogRatios.append((i, j, values[values.count / 2]))
        }
      }
    }
    return Self.solveGlobalExposureGains(count: projections.count, pairLogRatios: pairLogRatios)
  }

  private func failure(_ message: String) -> NSError {
    NSError(domain: "Sphere360Panorama", code: 1, userInfo: [NSLocalizedDescriptionKey: message])
  }

  private func makeIntrinsics(calibration: [String: Any]?, imageURL: URL, width: Int, height: Int, fovH: Double, fovV: Double) -> Intrinsics {
    guard let values = calibration?["intrinsicCalibration"] as? [NSNumber], values.count >= 4 else {
      let fy = Double(height) / (2.0 * tan(fovV * .pi / 360.0))
      let fxFromSession = Double(width) / (2.0 * tan(fovH * .pi / 360.0))
      let fx = abs(fxFromSession - fy) / max(fy, 1.0) > 0.03 ? fy : fxFromSession
      return Intrinsics(
        fx: fx,
        fy: fy,
        cx: Double(width - 1) / 2.0,
        cy: Double(height - 1) / 2.0
      )
    }
    var referenceWidth = 0.0
    var referenceHeight = 0.0
    if let preCorr = calibration?["preCorrectionActiveArray"] as? [NSNumber], preCorr.count >= 4 {
      referenceWidth = preCorr[2].doubleValue - preCorr[0].doubleValue
      referenceHeight = preCorr[3].doubleValue - preCorr[1].doubleValue
    }
    if referenceWidth <= 0 || referenceHeight <= 0,
       let active = calibration?["activeArray"] as? [NSNumber], active.count >= 4 {
      referenceWidth = active[2].doubleValue - active[0].doubleValue
      referenceHeight = active[3].doubleValue - active[1].doubleValue
    }
    if referenceWidth <= 0 || referenceHeight <= 0 {
      referenceWidth = (calibration?["jpegWidth"] as? NSNumber)?.doubleValue ?? 0
      referenceHeight = (calibration?["jpegHeight"] as? NSNumber)?.doubleValue ?? 0
    }
    if referenceWidth <= 0 || referenceHeight <= 0 {
      referenceWidth = Double(width)
      referenceHeight = Double(height)
    }
    var fx = values[0].doubleValue, fy = values[1].doubleValue
    var cx = values[2].doubleValue, cy = values[3].doubleValue
    let exifOrientation: UInt32 = {
      guard let source = CGImageSourceCreateWithURL(imageURL as CFURL, nil),
            let properties = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any],
            let value = properties[kCGImagePropertyOrientation] as? NSNumber else { return 1 }
      return value.uint32Value
    }()
    if width < height && referenceWidth > referenceHeight {
      let oldFx = fx, oldCx = cx
      fx = fy; fy = oldFx
      if exifOrientation == 8 { cx = cy; cy = referenceWidth - 1.0 - oldCx }
      else { cx = referenceHeight - 1.0 - cy; cy = oldCx }
      swap(&referenceWidth, &referenceHeight)
    }
    let imageAspect = Double(width) / Double(height)
    let referenceAspect = referenceWidth / referenceHeight
    if referenceAspect > imageAspect {
      let croppedWidth = referenceHeight * imageAspect
      cx -= (referenceWidth - croppedWidth) / 2.0
      referenceWidth = croppedWidth
    } else if referenceAspect < imageAspect {
      let croppedHeight = referenceWidth / imageAspect
      cy -= (referenceHeight - croppedHeight) / 2.0
      referenceHeight = croppedHeight
    }
    let sx = Double(width) / referenceWidth
    let sy = Double(height) / referenceHeight
    return Intrinsics(fx: fx * sx, fy: fy * sy, cx: cx * sx, cy: cy * sy)
  }

  private func imageDimensions(_ url: URL) -> (Int, Int)? {
    guard let source = CGImageSourceCreateWithURL(url as CFURL, nil),
          let props = CGImageSourceCopyPropertiesAtIndex(source, 0, nil) as? [CFString: Any],
          let rawW = (props[kCGImagePropertyPixelWidth] as? NSNumber)?.intValue,
          let rawH = (props[kCGImagePropertyPixelHeight] as? NSNumber)?.intValue,
          rawW > 0, rawH > 0 else { return nil }
    let orientation = (props[kCGImagePropertyOrientation] as? NSNumber)?.uint32Value ?? 1
    let swapped = orientation == 5 || orientation == 6 || orientation == 7 || orientation == 8
    var w = swapped ? rawH : rawW
    var h = swapped ? rawW : rawH
    let longEdge = max(w, h)
    if longEdge > 2048 {
      let scale = 2048.0 / Double(longEdge)
      w = max(1, Int((Double(w) * scale).rounded()))
      h = max(1, Int((Double(h) * scale).rounded()))
    }
    return (w, h)
  }

  private func loadRaster(_ url: URL) -> Raster? {
    autoreleasepool {
      guard let source = CGImageSourceCreateWithURL(url as CFURL, nil),
            let image = CGImageSourceCreateThumbnailAtIndex(
              source,
              0,
              [
                kCGImageSourceCreateThumbnailFromImageAlways: true,
                kCGImageSourceCreateThumbnailWithTransform: true,
                kCGImageSourceThumbnailMaxPixelSize: 2048,
              ] as CFDictionary
            ) else { return nil }
      let w = image.width, h = image.height, stride = w * 4
      let pointer = UnsafeMutablePointer<UInt8>.allocate(capacity: h * stride)
      defer { pointer.deallocate() }
      guard let ctx = CGContext(
        data: pointer, width: w, height: h, bitsPerComponent: 8, bytesPerRow: stride,
        space: CGColorSpaceCreateDeviceRGB(),
        bitmapInfo: CGImageAlphaInfo.premultipliedLast.rawValue | CGBitmapInfo.byteOrder32Big.rawValue
      ) else { return nil }
      ctx.draw(image, in: CGRect(x: 0, y: 0, width: w, height: h))
      let bytes = Array(UnsafeBufferPointer(start: pointer, count: h * stride))
      return Raster(width: w, height: h, rgba: bytes)
    }
  }

  private func project(_ frame: Frame, image: Raster, width: Int, height: Int) -> Projection {
    let n = width * height
    var pixels = [UInt32](repeating: 0, count: n)
    var valid = [UInt8](repeating: 0, count: n)
    var score = [Float](repeating: -1, count: n)
    var rSquared = [Float](repeating: 0, count: n)
    let q = frame.q.conjugate
    let lonCos = (0..<width).map { cos(Double.pi - 2.0 * Double.pi * (Double($0) + 0.5) / Double(width)) }
    let lonSin = (0..<width).map { sin(Double.pi - 2.0 * Double.pi * (Double($0) + 0.5) / Double(width)) }
    for y in 0..<height {
      let lat = Double.pi / 2.0 - Double.pi * (Double(y) + 0.5) / Double(height)
      let cl = cos(lat), sl = sin(lat)
      let rowOffset = y * width
      for x in 0..<width {
        let local = q.rotate(V3(x: cl * lonCos[x], y: cl * lonSin[x], z: sl))
        let depth = -local.z
        if depth <= 1e-4 { continue }
        let u = frame.k.cx + frame.k.fx * local.x / depth
        let v = frame.k.cy - frame.k.fy * local.y / depth
        if u < 0.5 || v < 0.5 || u >= Double(image.width) - 1.5 || v >= Double(image.height) - 1.5 { continue }
        let p = rowOffset + x
        pixels[p] = sampleImage(image, u: u, v: v)
        valid[p] = 1
        let nx = abs((u - frame.k.cx) / max(frame.k.cx, 1.0))
        let ny = abs((v - frame.k.cy) / max(frame.k.cy, 1.0))
        score[p] = Float(sqrt(max(1.0 - nx, 0.0) * max(1.0 - ny, 0.0)))
        rSquared[p] = Float(min(1.0, max(0.0, (nx * nx + ny * ny) * 0.5)))
      }
    }
    return Projection(pixels: pixels, valid: valid, score: score, rSquared: rSquared)
  }

  private func estimateRadialVignette(_ projections: [Projection], gains: [Double]) -> (Double, Double) {
    var logRatios: [Double] = []
    var r2First: [Double] = []
    var r2Second: [Double] = []
    for i in projections.indices {
      let first = projections[i]
      let g1 = gains[i]
      for j in (i + 1)..<projections.count {
        let second = projections[j]
        let g2 = gains[j]
        var p = 0
        while p < first.pixels.count {
          if first.valid[p] != 0 && second.valid[p] != 0 {
            let r2a = Double(first.rSquared[p])
            let r2b = Double(second.rSquared[p])
            if abs(r2a - r2b) >= 0.08 {
              let la = luma(first.pixels[p])
              let lb = luma(second.pixels[p])
              if la >= 30.0 && la <= 220.0 && lb >= 30.0 && lb <= 220.0 {
                let aLin = max(1e-4, Double(Self.srgbToLinear[Int((first.pixels[p] >> 8) & 255)]) * g1)
                let bLin = max(1e-4, Double(Self.srgbToLinear[Int((second.pixels[p] >> 8) & 255)]) * g2)
                logRatios.append(log(aLin / bLin))
                r2First.append(r2a)
                r2Second.append(r2b)
              }
            }
          }
          p += 13
        }
      }
    }
    var c1 = 0.0, c2 = 0.0
    let ok = sphere_estimate_vignette(Int32(logRatios.count), logRatios, r2First, r2Second, &c1, &c2)
    return ok != 0 ? (c1, c2) : (0.0, 0.0)
  }

  private func applyMultiBandLowFrequencyCorrection(
    pixels: inout [UInt32],
    covered: [UInt8],
    width: Int,
    height: Int,
    lowW: Int,
    lowH: Int,
    mbR: [Float],
    mbG: [Float],
    mbB: [Float]
  ) {
    let lowCount = lowW * lowH
    var sumR = [Float](repeating: 0, count: lowCount)
    var sumG = [Float](repeating: 0, count: lowCount)
    var sumB = [Float](repeating: 0, count: lowCount)
    var cnt = [Int](repeating: 0, count: lowCount)
    for y in 0..<height {
      let lowRow = min(lowH - 1, y * lowH / height) * lowW
      let outRow = y * width
      for x in 0..<width {
        let p = outRow + x
        if covered[p] == 0 { continue }
        let lp = lowRow + min(lowW - 1, x * lowW / width)
        let c = pixels[p]
        sumR[lp] += Self.srgbToLinear[Int((c >> 16) & 255)]
        sumG[lp] += Self.srgbToLinear[Int((c >> 8) & 255)]
        sumB[lp] += Self.srgbToLinear[Int(c & 255)]
        cnt[lp] += 1
      }
    }
    let eps: Float = 0.02
    var ratioR = [Float](repeating: 1, count: lowCount)
    var ratioG = [Float](repeating: 1, count: lowCount)
    var ratioB = [Float](repeating: 1, count: lowCount)
    for lp in 0..<lowCount where cnt[lp] > 0 {
      let inv = 1.0 / Float(cnt[lp])
      ratioR[lp] = min(1.33, max(0.75, (mbR[lp] + eps) / (sumR[lp] * inv + eps)))
      ratioG[lp] = min(1.33, max(0.75, (mbG[lp] + eps) / (sumG[lp] * inv + eps)))
      ratioB[lp] = min(1.33, max(0.75, (mbB[lp] + eps) / (sumB[lp] * inv + eps)))
    }
    for y in 0..<height {
      let lowRow = min(lowH - 1, y * lowH / height) * lowW
      let outRow = y * width
      for x in 0..<width {
        let p = outRow + x
        if covered[p] == 0 { continue }
        let lp = lowRow + min(lowW - 1, x * lowW / width)
        let c = pixels[p]
        let r = Self.srgbToLinear[Int((c >> 16) & 255)] * ratioR[lp]
        let g = Self.srgbToLinear[Int((c >> 8) & 255)] * ratioG[lp]
        let b = Self.srgbToLinear[Int(c & 255)] * ratioB[lp]
        pixels[p] = (Self.linearToSrgbByte(r) << 16) | (Self.linearToSrgbByte(g) << 8) | Self.linearToSrgbByte(b)
      }
    }
  }

  private func sampleRay(
    _ frame: Frame, image: Raster, qConj: Quaternion,
    vx: Double, vy: Double, vz: Double,
    gain: Double, vigC1: Double = 0.0, vigC2: Double = 0.0
  ) -> UInt32? {
    let local = qConj.rotate(V3(x: vx, y: vy, z: vz))
    let d = -local.z
    guard d > 1e-4 else { return nil }
    let u = frame.k.cx + frame.k.fx * local.x / d
    let v = frame.k.cy - frame.k.fy * local.y / d
    guard u >= 0.5, v >= 0.5, u < Double(image.width) - 1.5, v < Double(image.height) - 1.5 else { return nil }
    var effectiveGain = gain
    if abs(vigC1) >= 1e-3 || abs(vigC2) >= 1e-3 {
      let nx = (u - frame.k.cx) / max(frame.k.cx, 1.0)
      let ny = (v - frame.k.cy) / max(frame.k.cy, 1.0)
      let r2 = min(1.0, max(0.0, (nx * nx + ny * ny) * 0.5))
      let vig = min(1.12, max(0.68, 1.0 + vigC1 * r2 + vigC2 * r2 * r2))
      effectiveGain /= vig
    }
    return applyGain(sampleImage(image, u: u, v: v), effectiveGain)
  }

  private func sampleWarpedSecondary(
    secondary: [UInt32], secondaryValid: [UInt8],
    width: Int, height: Int, x: Int, y: Int,
    dxHigh: Float, dyHigh: Float, fallback: UInt32
  ) -> UInt32 {
    if abs(dxHigh) < 0.1 && abs(dyHigh) < 0.1 { return fallback }
    var sx = Float(x) + dxHigh
    while sx < 0 { sx += Float(width) }
    while sx >= Float(width) { sx -= Float(width) }
    let sy = min(Float(height - 1), max(0, Float(y) + dyHigh))
    let x0 = Int(sx) % width
    let x1 = (x0 + 1) % width
    let y0 = min(height - 1, max(0, Int(sy)))
    let y1 = min(height - 1, y0 + 1)
    let fx = sx - Float(Int(sx))
    let fy = sy - Float(y0)
    let p00 = y0 * width + x0, p10 = y0 * width + x1
    let p01 = y1 * width + x0, p11 = y1 * width + x1
    if secondaryValid[p00] == 0 || secondaryValid[p10] == 0 || secondaryValid[p01] == 0 || secondaryValid[p11] == 0 {
      return fallback
    }
    let c00 = secondary[p00], c10 = secondary[p10], c01 = secondary[p01], c11 = secondary[p11]
    let w00 = (1 - fx) * (1 - fy), w10 = fx * (1 - fy), w01 = (1 - fx) * fy, w11 = fx * fy
    let r = UInt32(min(255, max(0, Int(Float((c00 >> 16) & 255) * w00 + Float((c10 >> 16) & 255) * w10 + Float((c01 >> 16) & 255) * w01 + Float((c11 >> 16) & 255) * w11 + 0.5))))
    let g = UInt32(min(255, max(0, Int(Float((c00 >> 8) & 255) * w00 + Float((c10 >> 8) & 255) * w10 + Float((c01 >> 8) & 255) * w01 + Float((c11 >> 8) & 255) * w11 + 0.5))))
    let b = UInt32(min(255, max(0, Int(Float(c00 & 255) * w00 + Float(c10 & 255) * w10 + Float(c01 & 255) * w01 + Float(c11 & 255) * w11 + 0.5))))
    return (r << 16) | (g << 8) | b
  }

  private func refinePosesIfRequested(
    frames: inout [Frame],
    requested: Bool,
    requestedMode: String
  ) -> [String: Any] {
    let t0 = Date()
    func makeReport(_ status: String, reason: String? = nil, pairsEval: Int = 0, pairsAcc: Int = 0, matches: Int = 0, inliers: Int = 0, focal: Double = 1.0) -> [String: Any] {
      return [
        "requested_mode": requestedMode,
        "executed_mode": status == "SUCCESS" ? requestedMode : "DISABLED",
        "status": status,
        "frames_total": frames.count,
        "pairs_evaluated": pairsEval,
        "pairs_accepted": pairsAcc,
        "matches_total": matches,
        "inliers_total": inliers,
        "focal_scale": focal,
        "processing_time_ms": Int(Date().timeIntervalSince(t0) * 1000),
        "fallback_reason": reason ?? NSNull(),
        "matching_strategy": "CPP17_FAST9_RBRIEF_GRID_2PT_RANSAC_JOINT_FOCAL_BA",
      ]
    }
    if !requested { return makeReport("DISABLED", reason: "mode_disabled") }
    if frames.count < 2 { return makeReport("FALLBACK", reason: "fewer_than_two_frames") }

    // Extrai features FAST-9 + Harris + rBRIEF em 1024 px via C++17 core.
    let maxFeat: Int32 = 1500
    var bearings: [[V3]] = []
    var descs: [[UInt8]] = []
    var counts: [Int32] = []
    for frame in frames {
      var fBearings: [V3] = []
      var fDesc: [UInt8] = []
      var fCount: Int32 = 0
      autoreleasepool {
        guard let source = CGImageSourceCreateWithURL(frame.url as CFURL, nil),
              let cg = CGImageSourceCreateThumbnailAtIndex(source, 0, [
                kCGImageSourceCreateThumbnailFromImageAlways: true,
                kCGImageSourceCreateThumbnailWithTransform: true,
                kCGImageSourceThumbnailMaxPixelSize: 1024,
              ] as CFDictionary) else { return }
        let w = cg.width, h = cg.height
        var gray = [UInt8](repeating: 0, count: w * h)
        guard let ctx = CGContext(
          data: &gray, width: w, height: h, bitsPerComponent: 8, bytesPerRow: w,
          space: CGColorSpaceCreateDeviceGray(),
          bitmapInfo: CGImageAlphaInfo.none.rawValue
        ) else { return }
        ctx.draw(cg, in: CGRect(x: 0, y: 0, width: w, height: h))
        var outXy = [Float](repeating: 0, count: Int(maxFeat) * 2)
        var outDesc = [UInt8](repeating: 0, count: Int(maxFeat) * 32)
        let cnt = sphere_extract_features(gray, Int32(w), Int32(h), maxFeat, 8, &outXy, &outDesc)
        if cnt > 0 {
          let sx = Double(frame.width) / Double(w)
          let sy = Double(frame.height) / Double(h)
          fBearings.reserveCapacity(Int(cnt))
          for k in 0..<Int(cnt) {
            let u = Double(outXy[k * 2]) * sx
            let v = Double(outXy[k * 2 + 1]) * sy
            let x = (u - frame.k.cx) / frame.k.fx
            let y = -(v - frame.k.cy) / frame.k.fy
            let n = sqrt(x * x + y * y + 1.0)
            fBearings.append(V3(x: x / n, y: y / n, z: -1.0 / n))
          }
          fDesc = Array(outDesc.prefix(Int(cnt) * 32))
          fCount = cnt
        }
      }
      bearings.append(fBearings)
      descs.append(fDesc)
      counts.append(fCount)
    }

    // Pares com sobreposição geométrica aproximada (centro óptico < 75°).
    var candidates: [(Int, Int)] = []
    let centers = frames.map { $0.q.rotate(V3(x: 0, y: 0, z: -1)) }
    for i in frames.indices {
      var neigh: [(Int, Double)] = []
      for j in (i + 1)..<frames.count {
        let dot = centers[i].x * centers[j].x + centers[i].y * centers[j].y + centers[i].z * centers[j].z
        if dot > cos(75.0 * Double.pi / 180.0) { neigh.append((j, dot)) }
      }
      neigh.sort { $0.1 > $1.1 }
      for (j, _) in neigh.prefix(5) { candidates.append((i, j)) }
    }
    if candidates.isEmpty { return makeReport("FALLBACK", reason: "no_geometric_overlap_pairs") }

    var obsFrom: [Int32] = []
    var obsTo: [Int32] = []
    var obsA: [Double] = []
    var obsB: [Double] = []
    var totalMatches = 0, totalInliers = 0, pairsAccepted = 0

    for (i, j) in candidates {
      let cA = counts[i], cB = counts[j]
      if cA < 16 || cB < 16 { continue }
      var idxA = [Int32](repeating: 0, count: Int(cA))
      var idxB = [Int32](repeating: 0, count: Int(cA))
      let mCnt = Int(sphere_match_descriptors(cA, descs[i], cB, descs[j], 0.80, 64, &idxA, &idxB))
      totalMatches += mCnt
      if mCnt < 16 { continue }
      var fromXyz = [Double](repeating: 0, count: mCnt * 3)
      var toXyz = [Double](repeating: 0, count: mCnt * 3)
      for k in 0..<mCnt {
        let a = bearings[i][Int(idxA[k])]
        let b = bearings[j][Int(idxB[k])]
        fromXyz[k * 3] = a.x; fromXyz[k * 3 + 1] = a.y; fromXyz[k * 3 + 2] = a.z
        toXyz[k * 3] = b.x; toXyz[k * 3 + 1] = b.y; toXyz[k * 3 + 2] = b.z
      }
      var estQ = [Double](repeating: 0, count: 4)
      var inlierMask = [UInt8](repeating: 0, count: mCnt)
      let inl = Int(sphere_ransac_2pt_rotation(Int32(mCnt), fromXyz, toXyz, 2.0, 12, Int32(i * 1009 + j), &estQ, &inlierMask))
      if inl < 12 || Double(inl) <= 5.9 + 0.22 * Double(mCnt) { continue }
      // Verifica consistência com sensor IMU (<= 18°).
      let sensRel = frames[j].q.conjugate.multiply(frames[i].q)
      let dotQ = abs(estQ[0] * sensRel.w + estQ[1] * sensRel.x + estQ[2] * sensRel.y + estQ[3] * sensRel.z)
      let devDeg = 2.0 * acos(min(1.0, dotQ)) * 180.0 / Double.pi
      if devDeg > 18.0 { continue }
      pairsAccepted += 1
      totalInliers += inl
      for k in 0..<mCnt where inlierMask[k] != 0 {
        obsFrom.append(Int32(i))
        obsTo.append(Int32(j))
        obsA.append(contentsOf: [fromXyz[k * 3], fromXyz[k * 3 + 1], fromXyz[k * 3 + 2]])
        obsB.append(contentsOf: [toXyz[k * 3], toXyz[k * 3 + 1], toXyz[k * 3 + 2]])
      }
    }
    if pairsAccepted == 0 || obsFrom.isEmpty {
      return makeReport("FALLBACK", reason: "no_pair_passed_validation", pairsEval: candidates.count, matches: totalMatches)
    }

    var origQ = [Double](repeating: 0, count: frames.count * 4)
    for (idx, f) in frames.enumerated() {
      origQ[idx * 4] = f.q.w; origQ[idx * 4 + 1] = f.q.x; origQ[idx * 4 + 2] = f.q.y; origQ[idx * 4 + 3] = f.q.z
    }
    var outQ = origQ
    var focalScale: Double = 1.0
    sphere_bundle_adjust_joint(
      Int32(frames.count), origQ, origQ,
      Int32(obsFrom.count), obsFrom, obsTo, obsA, obsB,
      1, 1, &outQ, &focalScale
    )
    // Valida limite máximo de correção por frame (30°).
    for idx in frames.indices {
      let cand = Quaternion(w: outQ[idx * 4], x: outQ[idx * 4 + 1], y: outQ[idx * 4 + 2], z: outQ[idx * 4 + 3]).normalized()
      let dotQ = abs(cand.w * frames[idx].q.w + cand.x * frames[idx].q.x + cand.y * frames[idx].q.y + cand.z * frames[idx].q.z)
      let corrDeg = 2.0 * acos(min(1.0, dotQ)) * 180.0 / Double.pi
      if corrDeg > 30.0 {
        return makeReport("FALLBACK", reason: "rotation_correction_exceeded_limit", pairsEval: candidates.count, pairsAcc: pairsAccepted, matches: totalMatches, inliers: totalInliers)
      }
    }
    for idx in frames.indices {
      frames[idx].q = Quaternion(w: outQ[idx * 4], x: outQ[idx * 4 + 1], y: outQ[idx * 4 + 2], z: outQ[idx * 4 + 3]).normalized()
      if abs(focalScale - 1.0) > 1e-4 {
        frames[idx].k.fx *= focalScale
        frames[idx].k.fy *= focalScale
      }
    }
    return makeReport("SUCCESS", pairsEval: candidates.count, pairsAcc: pairsAccepted, matches: totalMatches, inliers: totalInliers, focal: focalScale)
  }

  private func sampleImage(_ image: Raster, u: Double, v: Double) -> UInt32 {
    let x = Int(u), y = Int(v)
    let dx = u - Double(x), dy = v - Double(y)
    let w00 = (1.0 - dx) * (1.0 - dy)
    let w10 = dx * (1.0 - dy)
    let w01 = (1.0 - dx) * dy
    let w11 = dx * dy
    let a = (y * image.width + x) * 4
    let b = a + 4
    let c = a + image.width * 4
    let d = c + 4
    let r = UInt32(min(255, max(0, Int(Double(image.rgba[a]) * w00 + Double(image.rgba[b]) * w10 + Double(image.rgba[c]) * w01 + Double(image.rgba[d]) * w11))))
    let g = UInt32(min(255, max(0, Int(Double(image.rgba[a + 1]) * w00 + Double(image.rgba[b + 1]) * w10 + Double(image.rgba[c + 1]) * w01 + Double(image.rgba[d + 1]) * w11))))
    let bl = UInt32(min(255, max(0, Int(Double(image.rgba[a + 2]) * w00 + Double(image.rgba[b + 2]) * w10 + Double(image.rgba[c + 2]) * w01 + Double(image.rgba[d + 2]) * w11))))
    return (r << 16) | (g << 8) | bl
  }

  private static let srgbToLinear: [Float] = (0..<256).map { i in
    let v = Double(i) / 255.0
    return Float(v <= 0.04045 ? v / 12.92 : pow((v + 0.055) / 1.055, 2.4))
  }

  private static let linearLutSize = 4096
  private static let linearToSrgb: [UInt32] = (0...linearLutSize).map { i in
    let v = Double(i) / Double(linearLutSize)
    let s = v <= 0.0031308 ? 12.92 * v : 1.055 * pow(v, 1.0 / 2.4) - 0.055
    return UInt32(min(255, max(0, Int(s * 255.0 + 0.5))))
  }

  private static func linearToSrgbByte(_ linear: Float) -> UInt32 {
    let clamped = min(1.0, max(0.0, linear))
    let idx = min(linearLutSize, max(0, Int(clamped * Float(linearLutSize) + 0.5)))
    return linearToSrgb[idx]
  }

  private func applyGain(_ c: UInt32, _ gain: Double) -> UInt32 {
    if abs(gain - 1.0) < 1e-4 { return c }
    let g = Float(gain)
    let r = Self.linearToSrgbByte(Self.srgbToLinear[Int((c >> 16) & 255)] * g)
    let gr = Self.linearToSrgbByte(Self.srgbToLinear[Int((c >> 8) & 255)] * g)
    let b = Self.linearToSrgbByte(Self.srgbToLinear[Int(c & 255)] * g)
    return (r << 16) | (gr << 8) | b
  }

  private func linearLuma(_ c: UInt32) -> Double {
    0.2126 * Double(Self.srgbToLinear[Int((c >> 16) & 255)])
      + 0.7152 * Double(Self.srgbToLinear[Int((c >> 8) & 255)])
      + 0.0722 * Double(Self.srgbToLinear[Int(c & 255)])
  }

  private func luma(_ c: UInt32) -> Double {
    0.299 * Double((c >> 16) & 255) + 0.587 * Double((c >> 8) & 255) + 0.114 * Double(c & 255)
  }

  private func colorDistance(_ a: UInt32, _ b: UInt32) -> Double {
    let r = Double(Int((a >> 16) & 255) - Int((b >> 16) & 255))
    let g = Double(Int((a >> 8) & 255) - Int((b >> 8) & 255))
    let bl = Double(Int(a & 255) - Int(b & 255))
    return sqrt(r * r + g * g + bl * bl) / 441.6729559
  }

  private func encodeJPEG(_ pixels: [UInt32], width: Int, height: Int, quality: CGFloat) throws -> Data {
    let rgba = UnsafeMutablePointer<UInt8>.allocate(capacity: pixels.count * 4)
    defer { rgba.deallocate() }
    rgba.initialize(repeating: 255, count: pixels.count * 4)
    for i in pixels.indices {
      rgba[i * 4] = UInt8((pixels[i] >> 16) & 255)
      rgba[i * 4 + 1] = UInt8((pixels[i] >> 8) & 255)
      rgba[i * 4 + 2] = UInt8(pixels[i] & 255)
    }
    guard let ctx = CGContext(
      data: rgba, width: width, height: height, bitsPerComponent: 8, bytesPerRow: width * 4,
      space: CGColorSpaceCreateDeviceRGB(),
      bitmapInfo: CGImageAlphaInfo.noneSkipLast.rawValue | CGBitmapInfo.byteOrder32Big.rawValue
    ), let image = ctx.makeImage() else {
      throw failure("Não foi possível compor o JPEG.")
    }
    let data = NSMutableData()
    guard let destination = CGImageDestinationCreateWithData(data, UTType.jpeg.identifier as CFString, 1, nil) else {
      throw failure("Não foi possível criar o JPEG.")
    }
    CGImageDestinationAddImage(destination, image, [kCGImageDestinationLossyCompressionQuality: quality] as CFDictionary)
    guard CGImageDestinationFinalize(destination) else {
      throw failure("Falha ao codificar o JPEG.")
    }
    return data as Data
  }

  private func encodeGrayPNG(_ values: [UInt8], width: Int, height: Int) throws -> Data {
    let bytes = UnsafeMutablePointer<UInt8>.allocate(capacity: values.count)
    defer { bytes.deallocate() }
    bytes.initialize(from: values, count: values.count)
    guard let ctx = CGContext(
      data: bytes, width: width, height: height, bitsPerComponent: 8, bytesPerRow: width,
      space: CGColorSpaceCreateDeviceGray(), bitmapInfo: CGImageAlphaInfo.none.rawValue
    ), let image = ctx.makeImage() else {
      throw failure("Não foi possível criar o mapa PNG.")
    }
    let data = NSMutableData()
    guard let dst = CGImageDestinationCreateWithData(data, UTType.png.identifier as CFString, 1, nil) else {
      throw failure("Não foi possível criar PNG.")
    }
    CGImageDestinationAddImage(dst, image, nil)
    guard CGImageDestinationFinalize(dst) else {
      throw failure("Falha ao codificar PNG.")
    }
    return data as Data
  }

  private func injectGPano(into jpeg: Data, output: URL, width: Int, height: Int) throws {
    let xml = "<x:xmpmeta xmlns:x=\"adobe:ns:meta/\"><rdf:RDF xmlns:rdf=\"http://www.w3.org/1999/02/22-rdf-syntax-ns#\"><rdf:Description rdf:about=\"\" xmlns:GPano=\"http://ns.google.com/photos/1.0/panorama/\" GPano:UsePanoramaViewer=\"True\" GPano:ProjectionType=\"equirectangular\" GPano:FullPanoWidthPixels=\"\(width)\" GPano:FullPanoHeightPixels=\"\(height)\" GPano:CroppedAreaImageWidthPixels=\"\(width)\" GPano:CroppedAreaImageHeightPixels=\"\(height)\" GPano:CroppedAreaLeftPixels=\"0\" GPano:CroppedAreaTopPixels=\"0\" /></rdf:RDF></x:xmpmeta>"
    var payload = Data("http://ns.adobe.com/xap/1.0/\0".utf8)
    payload.append(contentsOf: Data(xml.utf8))
    let length = payload.count + 2
    guard length < 65536, jpeg.count > 2 else { throw failure("Metadados GPano excedem o limite JPEG.") }
    var result = Data([0xff, 0xd8, 0xff, 0xe1, UInt8((length >> 8) & 255), UInt8(length & 255)])
    result.append(contentsOf: payload)
    result.append(contentsOf: jpeg.dropFirst(2))
    try result.write(to: output, options: .atomic)
  }
}
