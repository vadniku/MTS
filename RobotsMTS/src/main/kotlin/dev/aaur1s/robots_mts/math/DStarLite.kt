package dev.aaur1s.robots_mts.math

import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.utils.distanceBetweenPoints
import kotlin.math.ceil
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

class DStarLite {
    // Node class for D* Lite
    data class Cell(val x: Int, val y: Int) : Comparable<Cell> {
        constructor(xy: Pair<Int, Int>) : this(xy.first, xy.second)
        fun toPair() = Pair(x, y)
        override fun compareTo(other: Cell): Int {
            return when {
                x != other.x -> x - other.x
                else -> y - other.y
            }
        }
    }

    // Key for priority queue
    data class Key(val k1: Double, val k2: Double) : Comparable<Key> {
        override fun compareTo(other: Key): Int {
            return when {
                k1 != other.k1 -> (k1 - other.k1).toInt()
                else -> (k2 - other.k2).toInt()
            }
        }
    }

    // Cost and heuristic values
    private val gValues = mutableMapOf<Cell, Double>()
    private val rhsValues = mutableMapOf<Cell, Double>()
    private val queue = java.util.PriorityQueue<Pair<Key, Cell>>(compareBy { it.first })

    // Start and goal positions
    var startCell: Cell? = null
    var goalCell: Cell? = null

    // Last known robot position
    private var lastRobotPosition: Pair<Float, Float>? = null

    private var km = 0.0

    fun distanceBetweenCells(u: Cell, v: Cell): Float = distanceBetweenPoints(u.toPair(), v.toPair())

    fun initialize(startWorld: Pair<Float, Float>, goalWorld: Pair<Float, Float>) {
        startCell = Cell(Grid.worldToGrid(startWorld))
        goalCell = Cell(Grid.worldToGrid(goalWorld))

        km = 0.0
        gValues.clear()
        rhsValues.clear()
        queue.clear()

        // Initialize all nodes to infinity
        rhsValues[goalCell!!] = 0.0
        queue.add(Pair(calculateKey(goalCell!!), goalCell!!))
    }

    fun updateStartPosition(newStartWorld: Pair<Float, Float>) {
        val newStartCell = Cell(Grid.worldToGrid(newStartWorld))

        if (startCell != newStartCell) {
            km += heuristic(startCell!!, newStartCell)
            startCell = newStartCell
            updateVertex(startCell!!)
        }
    }

    private fun calculateKey(cell: Cell): Key {
        val minGrhs = min(gValues[cell] ?: Double.MAX_VALUE, rhsValues[cell] ?: Double.MAX_VALUE)
        return Key(
            minGrhs + heuristic(startCell!!, cell) + km,
            minGrhs
        )
    }

    private fun heuristic(cell1: Cell, cell2: Cell): Float = distanceBetweenCells(cell1, cell2)

    private fun cost(u: Cell, v: Cell): Double {
        // Check if either node is occupied
        if (isOccupied(u) || isOccupied(v)) {
            return Double.MAX_VALUE
        }

        // Base cost is Euclidean distance
        val baseCost = distanceBetweenCells(u, v)

        // Add penalty for cells near obstacles
        val obstaclePenalty = getObstacleProximityPenalty(v)

        return baseCost + obstaclePenalty
    }

    private fun isOccupied(cell: Cell): Boolean {
        val occupancy = Grid.getOccupancy(cell.x, cell.y)
        return occupancy > 0.7f // Threshold for occupied cells
    }

    private fun getObstacleProximityPenalty(cell: Cell): Double {
        val radiusCells = 2 * Robot.SIZE_IN_CELLS
        var penalty = 0.0

        for (dx in -radiusCells..radiusCells) {
            for (dy in -radiusCells..radiusCells) {
                val neighborX = cell.x + dx
                val neighborY = cell.y + dy
                val radius = sqrt((dx * dx + dy * dy).toDouble())
                if (Grid.isInGrid(neighborX, neighborY) and (radius < radiusCells)) {
                    val occupancy = Grid.getOccupancy(neighborX, neighborY)
                    if (occupancy > 0.5f) {
                        penalty += (1.0 / (radius + 1.0)) * occupancy.toDouble()
                    }
                }
            }
        }

        return penalty * 10.0 // Scale penalty
    }

    private fun getNeighbors(cell: Cell): List<Cell> {
        val neighbors = mutableListOf<Cell>()
        for (dx in -1..1) {
            for (dy in -1..1) {
                if (dx == 0 && dy == 0) continue
                val neighborX = cell.x + dx
                val neighborY = cell.y + dy
                if (Grid.isInGrid(neighborX, neighborY)) {
                    neighbors.add(Cell(neighborX, neighborY))
                }
            }
        }
        return neighbors
    }

    private fun updateVertex(u: Cell) {
        if (u != goalCell) {
            rhsValues[u] = getNeighbors(u).minOfOrNull { v -> (gValues[v] ?: Double.MAX_VALUE) + cost(u, v) } ?: Double.MAX_VALUE
        }

        // Remove from queue if present
        queue.removeIf { it.second == u }

        if ((gValues[u] ?: Double.MAX_VALUE) != (rhsValues[u] ?: Double.MAX_VALUE)) {
            queue.add(Pair(calculateKey(u), u))
        }
    }

    fun computeShortestPath() {
        while (queue.isNotEmpty() &&
            (queue.peek().first < calculateKey(startCell!!) ||
                    (rhsValues[startCell] ?: Double.MAX_VALUE) != (gValues[startCell] ?: Double.MAX_VALUE))) {

            val (kOld, u) = queue.poll()
            val kNew = calculateKey(u)

            if (kOld < kNew) {
                queue.add(Pair(kNew, u))
            } else if ((gValues[u] ?: Double.MAX_VALUE) > (rhsValues[u] ?: Double.MAX_VALUE)) {
                gValues[u] = rhsValues[u] ?: Double.MAX_VALUE
                getNeighbors(u).forEach { updateVertex(it) }
            } else {
                gValues[u] = Double.MAX_VALUE
                getNeighbors(u).forEach { updateVertex(it) }
                updateVertex(u)
            }
        }
    }

    fun getPathOfDistance(preferredDistanceMeters: Float = 0.3f): List<Pair<Float, Float>> {
        if (startCell == null || goalCell == null) return emptyList()

        computeShortestPath()

        if ((rhsValues[startCell] ?: Double.MAX_VALUE) == Double.MAX_VALUE) return emptyList()

        val path = mutableListOf<Pair<Float, Float>>()
        var currentCell = startCell ?: return emptyList()
        val startWorld = Grid.gridToWorld(currentCell.toPair())
        var distanceMeters = 0f

        while (currentCell != goalCell && distanceMeters < preferredDistanceMeters) {
            val currentWorld = Grid.gridToWorld(currentCell.toPair())
            path.add(currentWorld)

            val neighbors = getNeighbors(currentCell)
            currentCell = neighbors.minByOrNull { gValues[it] ?: Double.MAX_VALUE } ?: return emptyList()

            distanceMeters = distanceBetweenPoints(currentWorld, startWorld)
        }

        goalCell?.let {
            if (currentCell == it) {
                path.add(Grid.gridToWorld(it.toPair()))
            }
        }

        return path
    }

    fun getNextWaypoint(): Pair<Float, Float>? {
        if (startCell == null || goalCell == null) return null

        computeShortestPath()

        // If no path exists
        if ((rhsValues[startCell] ?: Double.MAX_VALUE) == Double.MAX_VALUE) {
            return null
        }

        // Find the best next node
        val neighbors = getNeighbors(startCell!!)
        val bestNeighbor = neighbors.minByOrNull {
            (gValues[it] ?: Double.MAX_VALUE) + cost(startCell!!, it)
        } ?: return null

        // Convert to world coordinates
        return Grid.gridToWorld(bestNeighbor.toPair())
    }

    fun handleEnvironmentChanges(changedCells: List<Cell>) {
        changedCells.forEach { node ->
            updateVertex(node)
            getNeighbors(node).forEach { updateVertex(it) }
        }
        computeShortestPath()
    }

    fun getChangedNodesSinceLastPosition(currentPosition: Pair<Float, Float>, radiusMeters: Float = 2f): List<Cell> {
        val changedCells = mutableListOf<Cell>()
        val currentGrid = Grid.worldToGrid(currentPosition)
        val currentCell = Cell(currentGrid)
        val radius = ceil(radiusMeters / GRID_RESOLUTION).toInt()

        val lastPos = lastRobotPosition
        lastRobotPosition = currentPosition

        if (lastPos == null) {
            // First call, check surrounding area
            for (dx in -radius..radius) {
                for (dy in -radius..radius) {
                    val x = currentCell.x + dx
                    val y = currentCell.y + dy
                    if (Grid.isInGrid(x, y)) {
                        changedCells.add(Cell(x, y))
                    }
                }
            }
        } else {
            // Check the area between last and current position
            val lastGrid = Grid.worldToGrid(lastPos)

            val minX = min(lastGrid.first, currentGrid.first) - radius
            val maxX = max(lastGrid.first, currentGrid.first) + radius
            val minY = min(lastGrid.second, currentGrid.second) - radius
            val maxY = max(lastGrid.second, currentGrid.second) + radius

            for (x in minX..maxX) {
                for (y in minY..maxY) {
                    if (Grid.isInGrid(x, y)) {
                        changedCells.add(Cell(x, y))
                    }
                }
            }
        }

        return changedCells
    }

    fun isGoalReached(toleranceMeters: Float = 0.1f): Boolean {
        val goal = goalCell ?: return false
        val currentCell = startCell ?: return false

        return distanceBetweenCells(goal, currentCell) <= toleranceMeters / GRID_RESOLUTION + 1
    }
}
