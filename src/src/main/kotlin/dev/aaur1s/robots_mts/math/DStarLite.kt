package dev.aaur1s.robots_mts.math

import kotlin.Double.Companion.POSITIVE_INFINITY
import kotlin.math.abs
import kotlin.math.min

// Key as pair comparator
private operator fun Pair<Double, Double>.compareTo(other: Pair<Double, Double>): Int {
    val cmpFirst = this.first.compareTo(other.first)
    return if (cmpFirst != 0) {
        cmpFirst
    } else {
        this.second.compareTo(other.second)
    }
}

// Define a Cell class representing each node in the grid
data class Cell(val row: Int, val column: Int) {
    var g = POSITIVE_INFINITY
    var rhs = POSITIVE_INFINITY
    var key = Pair(0.0, 0.0)
    val neighbors = mutableSetOf<Cell>()

    override fun toString() = "Cell(row=$row, column=$column)"
}

// DStarLite class implementing the algorithm
class DStarLite(
    val width: Int,
    val height: Int,
) {
    private val cells = List(width) { x -> List(height) { y -> Cell(x, y) } }

    init {
        repeat(width) { x ->
            repeat(height) { y ->
                cells[x][y].apply {
                    if (y < height - 1) neighbors.add(cells[x][y + 1])
                    if (x < width - 1) neighbors.add(cells[x + 1][y])
                    if (y > 0) neighbors.add(cells[x][y - 1])
                    if (x > 0) neighbors.add(cells[x - 1][y])
                }
            }
        }
    }

    private var km: Double = 0.0
    private val openList = PriorityQueue<Cell> { a, b -> a.key.compareTo(b.key) }

    var goal: Cell = this[0, 0]
        set(value) {
            field = value
            rebuild()
        }
    var start: Cell = this[0, 0]
        set(value) {
            km += heuristic(field, value)
            field = value
            rebuild()
        }

    // Rebuild cell values for updated cells
    private fun rebuild() {
        openList.clear()

        repeat(width) { x ->
            repeat(height) { y ->
                cells[x][y].apply {
                    g = POSITIVE_INFINITY
                    rhs = POSITIVE_INFINITY
                    key = Pair(0.0, 0.0)
                }
            }
        }

        goal.rhs = 0.0
        goal.key = calculateKey(goal)
        openList.add(goal)
    }

    // Heuristic function using Manhattan distance
    private fun heuristic(a: Cell, b: Cell) = (abs(a.row - b.row) + abs(a.column - b.column)).toDouble()

    // Calculate the key for a cell
    private fun calculateKey(u: Cell): Pair<Double, Double> {
        val mingRhs = min(u.g, u.rhs)
        val k1 = mingRhs + heuristic(start, u) + km
        val k2 = mingRhs
        return Pair(k1, k2)
    }

    // Update a vertex
    private fun updateVertex(u: Cell) {
        if (u != goal) {
            u.rhs = u.neighbors.minOf { it.g + cost(u, it) }
        }
        openList.remove(u)
        if (u.g != u.rhs) {
            u.key = calculateKey(u)
            openList.add(u)
        }
    }

    // Compute the shortest path
    private fun computeShortestPath() {
        while (openList.isNotEmpty() && (openList.peek().key < calculateKey(start) || start.rhs != start.g)) {
            val u = openList.poll()
            if (u.key < calculateKey(u)) {
                u.key = calculateKey(u)
                openList.add(u)
            } else if (u.g > u.rhs) {
                u.g = u.rhs
                u.neighbors.forEach(::updateVertex)
            } else {
                u.g = POSITIVE_INFINITY
                updateVertex(u)
                u.neighbors.forEach(::updateVertex)
            }
        }
    }

    // Plan the path from start to goal
    fun computePath(): List<Cell>? {
        computeShortestPath()
        if (start.g == POSITIVE_INFINITY) {
            return null // No path found
        }
        val path = mutableListOf<Cell>()
        var current = start
        while (current != goal) {
            path.add(current)
            val next = current.neighbors.minByOrNull { it.g + cost(current, it) }
            if (next == null || next.g == POSITIVE_INFINITY) {
                return null // No path found
            }
            current = next
        }
        path.add(goal)
        return path
    }

    fun nextCell(): Cell? = computePath()?.getOrNull(1)

    //fun nextCenterVector(): Vector? = nextCell()?.let { Vector(it.column, it.row) + 0.5 }

    // Cost of movement of edge between cells
    private fun cost(a: Cell, b: Cell) = 1.0

    // Access the cells array
    operator fun get(row: Int, column: Int) = cells[row][column]

    // Update edge by cells
    operator fun set(u: Cell, v: Cell, hasWay: Boolean) {
        if (hasWay) {
            u.neighbors.add(v)
            v.neighbors.add(u)
        } else {
            u.neighbors.remove(v)
            v.neighbors.remove(u)
        }
        runCatching {
            updateVertex(u)
            updateVertex(v)
        }
    }

//    override fun toString() = cells.prettyString(15) { this.key.toString() }
}