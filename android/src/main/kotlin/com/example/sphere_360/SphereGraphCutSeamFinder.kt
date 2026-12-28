package com.example.sphere_360

import kotlin.math.abs
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

/**
 * Seam Finder ótimo via α-expansion com Min-Cut / Max-Flow (Dinic) e
 * periodicidade horizontal 0°/360° (Boykov & Kolmogorov, IEEE TPAMI 2004;
 * Kwatra et al., SIGGRAPH 2003; Agarwala et al., SIGGRAPH 2004).
 *
 * Minimiza a energia global:
 *   E(L) = Σ_p D_p(L_p) + Σ_(p,q) V_pq(L_p, L_q)
 * com termo par-a-par simétrico COLOR_GRAD, desviando emendas de objetos com
 * paralaxe e bordas de alto contraste sem cortes na fronteira ±180°.
 */
internal object SphereGraphCutSeamFinder {
    private const val INF = 1_000_000f

    fun findSeams(
        projected: List<SphereReferencePanoramaGenerator.LowProjection>,
        gradients: List<FloatArray>,
        initialLabels: IntArray,
        width: Int,
        height: Int,
        cycles: Int = 2,
    ): IntArray {
        val count = width * height
        if (projected.size <= 1 || count == 0) return initialLabels.copyOf()
        val labels = initialLabels.copyOf()

        if (SphereNativeCore.isAvailable) {
            val nf = projected.size
            val flatPixels = IntArray(nf * count)
            val flatValid = ByteArray(nf * count)
            val flatScore = FloatArray(nf * count)
            val flatGrad = FloatArray(nf * count)
            for (f in 0 until nf) {
                val off = f * count
                val proj = projected[f]
                System.arraycopy(proj.pixels, 0, flatPixels, off, count)
                System.arraycopy(proj.score, 0, flatScore, off, count)
                System.arraycopy(gradients[f], 0, flatGrad, off, count)
                for (p in 0 until count) {
                    if (proj.valid[p]) flatValid[off + p] = 1
                }
            }
            SphereNativeCore.nativeGraphCutSeams(
                nf, width, height, flatPixels, flatValid, flatScore, flatGrad, labels, cycles
            )
            return labels
        }

        // Executa ciclos de α-expansion (cada iteração testa expandir o rótulo
        // `alpha` contra o rótulo atual em todos os pixels cobertos por `alpha`).
        repeat(cycles) {
            var changedTotal = 0
            for (alpha in projected.indices) {
                changedTotal += expandLabel(
                    alpha = alpha,
                    projected = projected,
                    gradients = gradients,
                    labels = labels,
                    width = width,
                    height = height,
                )
            }
            if (changedTotal == 0) return labels
        }
        return labels
    }

    private fun expandLabel(
        alpha: Int,
        projected: List<SphereReferencePanoramaGenerator.LowProjection>,
        gradients: List<FloatArray>,
        labels: IntArray,
        width: Int,
        height: Int,
    ): Int {
        val alphaProj = projected[alpha]
        val n = width * height
        // Mapeia apenas pixels onde `alpha` é válido e pode competir com o rótulo atual.
        val nodeOf = IntArray(n) { -1 }
        val pixelOf = IntArray(n)
        var numNodes = 0
        for (p in 0 until n) {
            if (alphaProj.valid[p] && labels[p] >= 0) {
                nodeOf[p] = numNodes
                pixelOf[numNodes] = p
                numNodes++
            }
        }
        if (numNodes == 0) return 0

        // Source = manter rótulo atual (labels[p]); Sink = adotar `alpha`.
        // Subgrafo de expansão: nós 0..(numNodes-1), source = numNodes, sink = numNodes + 1.
        // Quando dois vizinhos têm rótulos atuais diferentes (l_p != l_q), um nó
        // auxiliar (Boykov-Kolmogorov α-expansion) mantém o grafo submodular exato.
        val source = numNodes
        val sink = numNodes + 1
        // Estima capacidade máxima de nós/arestas (incluindo nós auxiliares).
        val graph = DinicGraph(numNodes + 2 + numNodes)

        for (u in 0 until numNodes) {
            val p = pixelOf[u]
            val cur = labels[p]
            val dataAlpha = (1f - alphaProj.score[p]) * 0.22f
            if (cur == alpha) {
                // Já é alpha: custo infinito para mudar para outro rótulo (mantém em sink).
                graph.addEdge(u, sink, INF)
            } else {
                val dataCur = (1f - projected[cur].score[p]) * 0.22f
                // Se u ficar no lado SOURCE -> mantém `cur` (paga dataCur na aresta u->sink).
                // Se u ficar no lado SINK   -> vira `alpha` (paga dataAlpha na aresta source->u).
                graph.addEdge(source, u, dataAlpha)
                graph.addEdge(u, sink, dataCur)
            }
        }

        // Arestas 4-conectadas (direita com wrap 360° e baixo sem wrap polar).
        for (u in 0 until numNodes) {
            val p = pixelOf[u]
            val y = p / width
            val x = p - y * width
            val rightP = y * width + if (x == width - 1) 0 else x + 1
            addPairwiseTerm(graph, source, sink, u, p, rightP, nodeOf, alpha, projected, gradients, labels)
            if (y + 1 < height) {
                val downP = (y + 1) * width + x
                addPairwiseTerm(graph, source, sink, u, p, downP, nodeOf, alpha, projected, gradients, labels)
            }
            // Aresta com vizinho esquerdo/superior fora da região válida de `alpha`:
            // penaliza mudar `u` para `alpha` se o vizinho fixo tem rótulo != alpha.
            val leftP = y * width + if (x == 0) width - 1 else x - 1
            if (nodeOf[leftP] < 0) {
                addBoundaryTerm(graph, source, sink, u, p, leftP, alpha, projected, gradients, labels)
            }
            if (y > 0) {
                val upP = (y - 1) * width + x
                if (nodeOf[upP] < 0) {
                    addBoundaryTerm(graph, source, sink, u, p, upP, alpha, projected, gradients, labels)
                }
            }
        }

        graph.maxFlow(source, sink)
        val inSource = graph.sourceSideReachable(source)

        var changed = 0
        for (u in 0 until numNodes) {
            if (!inSource[u]) {
                val p = pixelOf[u]
                if (labels[p] != alpha) {
                    labels[p] = alpha
                    changed++
                }
            }
        }
        return changed
    }

    private fun addBoundaryTerm(
        graph: DinicGraph,
        source: Int,
        sink: Int,
        u: Int,
        p: Int,
        q: Int,
        alpha: Int,
        projected: List<SphereReferencePanoramaGenerator.LowProjection>,
        gradients: List<FloatArray>,
        labels: IntArray,
    ) {
        val lq = labels[q]
        if (lq < 0) return
        val lp = labels[p]
        val costKeep = if (lp == lq) 0f else edgeCost(p, q, lp, lq, projected, gradients)
        val costAlpha = if (alpha == lq) 0f else edgeCost(p, q, alpha, lq, projected, gradients)
        if (costAlpha > 0f) graph.addEdge(source, u, costAlpha)
        if (costKeep > 0f) graph.addEdge(u, sink, costKeep)
    }

    private fun addPairwiseTerm(
        graph: DinicGraph,
        source: Int,
        sink: Int,
        u: Int,
        p: Int,
        q: Int,
        nodeOf: IntArray,
        alpha: Int,
        projected: List<SphereReferencePanoramaGenerator.LowProjection>,
        gradients: List<FloatArray>,
        labels: IntArray,
    ) {
        val v = nodeOf[q]
        if (v < 0) {
            addBoundaryTerm(graph, source, sink, u, p, q, alpha, projected, gradients, labels)
            return
        }
        val lp = labels[p]
        val lq = labels[q]
        if (lp == lq) {
            if (lp == alpha) return
            // Ambos têm o mesmo rótulo atual != alpha: custo simétrico se apenas um virar alpha.
            val w = edgeCost(p, q, lp, alpha, projected, gradients)
            if (w > 0f) {
                graph.addEdge(u, v, w)
                graph.addEdge(v, u, w)
            }
        } else {
            // Rótulos atuais distintos (lp != lq): construção clássica de
            // Boykov-Kolmogorov com nó auxiliar `aux` para garantir submodularidade.
            val wPq = edgeCost(p, q, lp, lq, projected, gradients)
            val wPa = if (lp == alpha) 0f else edgeCost(p, q, lp, alpha, projected, gradients)
            val wQa = if (lq == alpha) 0f else edgeCost(p, q, lq, alpha, projected, gradients)
            val aux = graph.addAuxiliaryNode()
            if (wPa > 0f) {
                graph.addEdge(u, aux, wPa)
                graph.addEdge(aux, u, wPa)
            }
            if (wQa > 0f) {
                graph.addEdge(v, aux, wQa)
                graph.addEdge(aux, v, wQa)
            }
            if (wPq > 0f) {
                graph.addEdge(aux, sink, wPq)
            }
        }
    }

    private fun edgeCost(
        p: Int,
        q: Int,
        i: Int,
        j: Int,
        projected: List<SphereReferencePanoramaGenerator.LowProjection>,
        gradients: List<FloatArray>,
    ): Float {
        val fi = projected[i]
        val fj = projected[j]
        val diffP = if (fi.valid[p] && fj.valid[p]) colorDistance(fi.pixels[p], fj.pixels[p]) else 0.35f
        val diffQ = if (fi.valid[q] && fj.valid[q]) colorDistance(fi.pixels[q], fj.pixels[q]) else diffP
        val gradP = (if (fi.valid[p]) gradients[i][p] else 0f) + (if (fj.valid[p]) gradients[j][p] else 0f)
        val gradQ = (if (fi.valid[q]) gradients[i][q] else 0f) + (if (fj.valid[q]) gradients[j][q] else 0f)
        return 0.12f + (diffP + diffQ) * 0.75f + (gradP + gradQ) * 0.35f
    }

    private fun colorDistance(a: Int, b: Int): Float {
        val dr = (((a shr 16) and 0xff) - ((b shr 16) and 0xff)).toDouble()
        val dg = (((a shr 8) and 0xff) - ((b shr 8) and 0xff)).toDouble()
        val db = ((a and 0xff) - (b and 0xff)).toDouble()
        return (sqrt(dr * dr + dg * dg + db * db) / 441.6729559).toFloat()
    }

    /** Implementação compacta em arrays primitivos do algoritmo de Dinic (zero boxing). */
    private class DinicGraph(initialNodeCapacity: Int) {
        private var nodeCount = initialNodeCapacity
        private var head = IntArray(max(16, initialNodeCapacity * 2)) { -1 }
        private var to = IntArray(max(64, initialNodeCapacity * 10))
        private var cap = FloatArray(to.size)
        private var next = IntArray(to.size)
        private var edgeCount = 0

        fun addAuxiliaryNode(): Int {
            val id = nodeCount++
            if (id >= head.size) {
                val oldSize = head.size
                head = head.copyOf(oldSize * 2)
                for (i in oldSize until head.size) head[i] = -1
            }
            return id
        }

        fun addEdge(u: Int, v: Int, capacity: Float) {
            if (capacity <= 1e-7f) return
            if (edgeCount + 2 > to.size) {
                val newSize = to.size * 2
                to = to.copyOf(newSize)
                cap = cap.copyOf(newSize)
                next = next.copyOf(newSize)
            }
            to[edgeCount] = v; cap[edgeCount] = capacity; next[edgeCount] = head[u]; head[u] = edgeCount++
            to[edgeCount] = u; cap[edgeCount] = 0f; next[edgeCount] = head[v]; head[v] = edgeCount++
        }

        fun maxFlow(source: Int, sink: Int): Float {
            val level = IntArray(nodeCount)
            val queue = IntArray(nodeCount)
            val iter = IntArray(nodeCount)
            var flow = 0f
            while (bfs(source, sink, level, queue)) {
                System.arraycopy(head, 0, iter, 0, nodeCount)
                while (true) {
                    val pushed = dfs(source, sink, Float.POSITIVE_INFINITY, level, iter)
                    if (pushed <= 1e-6f) break
                    flow += pushed
                }
            }
            return flow
        }

        fun sourceSideReachable(source: Int): BooleanArray {
            val visited = BooleanArray(nodeCount)
            val queue = IntArray(nodeCount)
            var qHead = 0; var qTail = 0
            visited[source] = true
            queue[qTail++] = source
            while (qHead < qTail) {
                val u = queue[qHead++]
                var e = head[u]
                while (e != -1) {
                    val v = to[e]
                    if (!visited[v] && cap[e] > 1e-6f) {
                        visited[v] = true
                        queue[qTail++] = v
                    }
                    e = next[e]
                }
            }
            return visited
        }

        private fun bfs(source: Int, sink: Int, level: IntArray, queue: IntArray): Boolean {
            level.fill(-1)
            var qHead = 0; var qTail = 0
            level[source] = 0
            queue[qTail++] = source
            while (qHead < qTail) {
                val u = queue[qHead++]
                var e = head[u]
                while (e != -1) {
                    val v = to[e]
                    if (level[v] < 0 && cap[e] > 1e-6f) {
                        level[v] = level[u] + 1
                        if (v == sink) return true
                        queue[qTail++] = v
                    }
                    e = next[e]
                }
            }
            return level[sink] >= 0
        }

        private fun dfs(u: Int, sink: Int, pushed: Float, level: IntArray, iter: IntArray): Float {
            if (u == sink || pushed <= 1e-6f) return pushed
            var e = iter[u]
            while (e != -1) {
                iter[u] = e
                val v = to[e]
                if (level[v] == level[u] + 1 && cap[e] > 1e-6f) {
                    val tr = dfs(v, sink, min(pushed, cap[e]), level, iter)
                    if (tr > 1e-6f) {
                        cap[e] -= tr
                        cap[e xor 1] += tr
                        return tr
                    }
                }
                e = next[e]
            }
            return 0f
        }
    }
}
