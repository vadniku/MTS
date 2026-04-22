package dev.aaur1s.robots_mts.math

import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.utils.distanceBetweenPoints
import java.awt.Color
import java.awt.image.BufferedImage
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

//        if (startCell != newStartCell) {
        km += heuristic(startCell!!, newStartCell)
        startCell = newStartCell
        updateVertex(startCell!!)
//        }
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
        val radiusCells = Robot.SIZE_IN_CELLS / 2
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
        // Use A* to compute full path from start to goal on the occupancy grid.
        if (startCell == null || goalCell == null) return emptyList()

        data class Node(val cell: Cell)
        val start = startCell!!
        val goal = goalCell!!

        val openSet = java.util.PriorityQueue(compareBy<Pair<Double, Cell>> { it.first })
        val cameFrom = mutableMapOf<Cell, Cell>()
        val gScore = mutableMapOf<Cell, Double>().withDefault { Double.MAX_VALUE }
        val fScore = mutableMapOf<Cell, Double>().withDefault { Double.MAX_VALUE }

        gScore[start] = 0.0
        fScore[start] = heuristic(start, goal).toDouble()
        openSet.add(Pair(fScore[start]!!, start))

        val dirs = listOf(Pair(1,0), Pair(-1,0), Pair(0,1), Pair(0,-1)) // 4-connected

        fun isFree(cell: Cell): Boolean {
            return Grid.isInGrid(cell.x, cell.y) && Grid.getOccupancy(cell.x, cell.y) < 0.5f
        }

        while (openSet.isNotEmpty()) {
            val (_, current) = openSet.poll()
            if (current == goal) {
                // reconstruct path
                val pathCells = mutableListOf<Cell>()
                var cur: Cell? = current
                while (cur != null) {
                    pathCells.add(cur)
                    cur = cameFrom[cur]
                }
                pathCells.reverse()
                return pathCells.map { Grid.gridToWorld(it.toPair()) }
            }

            for ((dx, dy) in dirs) {
                val neighbor = Cell(current.x + dx, current.y + dy)
                if (!isFree(neighbor)) continue
                val tentativeG = gScore.getValue(current) + 1.0 // cost=1 per cell
                if (tentativeG < gScore.getValue(neighbor)) {
                    cameFrom[neighbor] = current
                    gScore[neighbor] = tentativeG
                    val f = tentativeG + heuristic(neighbor, goal).toDouble()
                    fScore[neighbor] = f
                    // If neighbor not in openSet, add. PriorityQueue has no decrease-key; re-addting is acceptable.
                    openSet.add(Pair(f, neighbor))
                }
            }
        }

        // no path
        return emptyList()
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

    fun render(): BufferedImage {
        val image = Grid.render()
        val path = getCellPath()
        val radius = Robot.SIZE_IN_CELLS / 2
        for (cell in path) {
            val (x, y) = cell.toPair()
            for (dx in -radius..radius) {
                for (dy in -radius..radius) {
                    val dist = sqrt((dx*dx + dy*dy).toDouble())
                    if (dist < radius) {
                        val greenIntensity = (dist/radius*255).toInt().coerceIn(0, 255)
                        val color = Color(255-greenIntensity, 255, 255-greenIntensity, 100)
                        image.setRGB(y+dy, x+dx, color.rgb)
                    }
                }
            }
        }
        return image
    }
}
