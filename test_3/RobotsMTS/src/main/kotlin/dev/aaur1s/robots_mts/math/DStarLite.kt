package dev.aaur1s.robots_mts.math

import dev.aaur1s.robots_mts.robot.RobotData
import kotlin.math.max
import kotlin.math.min
import kotlin.math.sqrt

// D* Lite implementation
class DStarLite(
    private val gridMappingSystem: GridMappingSystem,
    private val robotRadius: Float = 0.3f // Robot radius in meters
) {
    // Node class for D* Lite
    data class Node(val x: Int, val y: Int) : Comparable<Node> {
        override fun compareTo(other: Node): Int {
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
    private val gValues = mutableMapOf<Node, Double>()
    private val rhsValues = mutableMapOf<Node, Double>()
    private val queue = java.util.PriorityQueue<Pair<Key, Node>>(compareBy { it.first })

    // Start and goal positions
    var startNode: Node? = null
    private var goalNode: Node? = null

    // Last known robot position
    private var lastRobotPosition: Pair<Float, Float>? = null

    // KM parameter for D* Lite
    private var km = 0.0

    /**
     * Initialize D* Lite with start and goal positions
     */
    fun initialize(startWorld: Pair<Float, Float>, goalWorld: Pair<Float, Float>) {
        val startX = gridMappingSystem.worldToGrid(startWorld.first)
        val startY = gridMappingSystem.worldToGrid(startWorld.second)
        val goalX = gridMappingSystem.worldToGrid(goalWorld.first)
        val goalY = gridMappingSystem.worldToGrid(goalWorld.second)

        startNode = Node(startX, startY)
        goalNode = Node(goalX, goalY)

        km = 0.0
        gValues.clear()
        rhsValues.clear()
        queue.clear()

        // Initialize all nodes to infinity
        rhsValues[goalNode!!] = 0.0
        queue.add(Pair(calculateKey(goalNode!!), goalNode!!))
    }

    /**
     * Update the start position (robot moved)
     */
    fun updateStartPosition(newStartWorld: Pair<Float, Float>) {
        val newStartX = gridMappingSystem.worldToGrid(newStartWorld.first)
        val newStartY = gridMappingSystem.worldToGrid(newStartWorld.second)
        val newStartNode = Node(newStartX, newStartY)

        if (startNode != newStartNode) {
            km += heuristic(startNode!!, newStartNode)
            startNode = newStartNode
            updateVertex(startNode!!)
        }
    }

    /**
     * Calculate key for priority queue
     */
    private fun calculateKey(node: Node): Key {
        val minGrhs = min(gValues[node] ?: Double.MAX_VALUE, rhsValues[node] ?: Double.MAX_VALUE)
        return Key(
            minGrhs + heuristic(startNode!!, node) + km,
            minGrhs
        )
    }

    /**
     * Heuristic function (Euclidean distance)
     */
    private fun heuristic(node1: Node, node2: Node): Double {
        val dx = (node1.x - node2.x).toDouble()
        val dy = (node1.y - node2.y).toDouble()
        return sqrt(dx * dx + dy * dy)
    }

    /**
     * Get cost between two adjacent nodes
     */
    private fun cost(u: Node, v: Node): Double {
        // Check if either node is occupied
        if (isOccupied(u) || isOccupied(v)) {
            return Double.MAX_VALUE
        }

        // Base cost is Euclidean distance
        val dx = (u.x - v.x).toDouble()
        val dy = (u.y - v.y).toDouble()
        val baseCost = sqrt(dx * dx + dy * dy)

        // Add penalty for cells near obstacles
        val obstaclePenalty = getObstacleProximityPenalty(v)

        return baseCost + obstaclePenalty
    }

    /**
     * Check if a node is occupied
     */
    private fun isOccupied(node: Node): Boolean {
        val occupancy = gridMappingSystem.getOccupancy(node.x, node.y)
        return occupancy > 0.7f // Threshold for occupied cells
    }

    /**
     * Get penalty for being near obstacles
     */
    private fun getObstacleProximityPenalty(node: Node): Double {
        val radiusCells = (robotRadius / GRID_RESOLUTION).toInt()
        var penalty = 0.0

        // Check surrounding cells
        for (dx in -radiusCells..radiusCells) {
            for (dy in -radiusCells..radiusCells) {
                val neighborX = node.x + dx
                val neighborY = node.y + dy
                if (gridMappingSystem.isInGrid(neighborX, neighborY)) {
                    val occupancy = gridMappingSystem.getOccupancy(neighborX, neighborY)
                    if (occupancy > 0.5f) { // Partially occupied or occupied
                        val distance = sqrt((dx * dx + dy * dy).toDouble())
                        penalty += (1.0 / (distance + 1.0)) * occupancy.toDouble()
                    }
                }
            }
        }

        return penalty * 10.0 // Scale penalty
    }

    /**
     * Get neighbors of a node (8-connected)
     */
    private fun getNeighbors(node: Node): List<Node> {
        val neighbors = mutableListOf<Node>()
        for (dx in -1..1) {
            for (dy in -1..1) {
                if (dx == 0 && dy == 0) continue
                val neighborX = node.x + dx
                val neighborY = node.y + dy
                if (gridMappingSystem.isInGrid(neighborX, neighborY)) {
                    neighbors.add(Node(neighborX, neighborY))
                }
            }
        }
        return neighbors
    }

    /**
     * Update vertex in D* Lite algorithm
     */
    private fun updateVertex(u: Node) {
        if (u != goalNode) {
            rhsValues[u] = getNeighbors(u).minOfOrNull { v -> (gValues[v] ?: Double.MAX_VALUE) + cost(u, v) } ?: Double.MAX_VALUE
        }

        // Remove from queue if present
        queue.removeIf { it.second == u }

        if ((gValues[u] ?: Double.MAX_VALUE) != (rhsValues[u] ?: Double.MAX_VALUE)) {
            queue.add(Pair(calculateKey(u), u))
        }
    }

    /**
     * Compute shortest path using D* Lite
     */
    fun computeShortestPath() {
        while (queue.isNotEmpty() &&
            (queue.peek().first < calculateKey(startNode!!) ||
                    (rhsValues[startNode] ?: Double.MAX_VALUE) != (gValues[startNode] ?: Double.MAX_VALUE))) {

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

    /**
     * Get the next waypoint in the path
     */
    fun getNextWaypoint(): Pair<Float, Float>? {
        if (startNode == null || goalNode == null) return null

        computeShortestPath()

        // If no path exists
        if ((rhsValues[startNode] ?: Double.MAX_VALUE) == Double.MAX_VALUE) {
            return null
        }

        // Find the best next node
        val neighbors = getNeighbors(startNode!!)
        val bestNeighbor = neighbors.minByOrNull {
            (gValues[it] ?: Double.MAX_VALUE) + cost(startNode!!, it)
        } ?: return null

        // Convert to world coordinates
        val worldX = gridMappingSystem.gridToWorld(bestNeighbor.x)
        val worldY = gridMappingSystem.gridToWorld(bestNeighbor.y)

        return Pair(worldX, worldY)
    }

    /**
     * Get the complete path (for visualization)
     */
    fun getCompletePath(): List<Pair<Float, Float>> {
        val path = mutableListOf<Pair<Float, Float>>()
        var current = startNode ?: return emptyList()

        while (current != goalNode) {
            val worldX = gridMappingSystem.gridToWorld(current.x)
            val worldY = gridMappingSystem.gridToWorld(current.y)
            path.add(Pair(worldX, worldY))

            val neighbors = getNeighbors(current)
            current = neighbors.minByOrNull { gValues[it] ?: Double.MAX_VALUE } ?: break
        }

        // Add goal node
        goalNode?.let {
            val worldX = gridMappingSystem.gridToWorld(it.x)
            val worldY = gridMappingSystem.gridToWorld(it.y)
            path.add(Pair(worldX, worldY))
        }

        return path
    }

    /**
     * Handle environment changes (call this when grid is updated)
     */
    fun handleEnvironmentChanges(changedNodes: List<Node>) {
        changedNodes.forEach { node ->
            updateVertex(node)
            getNeighbors(node).forEach { updateVertex(it) }
        }
        computeShortestPath()
    }

    /**
     * Get changed nodes since last update (for efficiency)
     */
    fun getChangedNodesSinceLastPosition(currentPosition: Pair<Float, Float>): List<Node> {
        val changedNodes = mutableListOf<Node>()
        val currentGridX = gridMappingSystem.worldToGrid(currentPosition.first)
        val currentGridY = gridMappingSystem.worldToGrid(currentPosition.second)
        val currentNode = Node(currentGridX, currentGridY)

        val lastPos = lastRobotPosition
        lastRobotPosition = currentPosition

        if (lastPos == null) {
            // First call, check surrounding area
            val radius = (2.0 / GRID_RESOLUTION).toInt() // 2 meter radius
            for (dx in -radius..radius) {
                for (dy in -radius..radius) {
                    val x = currentNode.x + dx
                    val y = currentNode.y + dy
                    if (gridMappingSystem.isInGrid(x, y)) {
                        changedNodes.add(Node(x, y))
                    }
                }
            }
        } else {
            // Check the area between last and current position
            val lastGridX = gridMappingSystem.worldToGrid(lastPos.first)
            val lastGridY = gridMappingSystem.worldToGrid(lastPos.second)

            val minX = min(lastGridX, currentGridX) - 10
            val maxX = max(lastGridX, currentGridX) + 10
            val minY = min(lastGridY, currentGridY) - 10
            val maxY = max(lastGridY, currentGridY) + 10

            for (x in minX..maxX) {
                for (y in minY..maxY) {
                    if (gridMappingSystem.isInGrid(x, y)) {
                        changedNodes.add(Node(x, y))
                    }
                }
            }
        }

        return changedNodes
    }
}

// Path Planning Controller
class PathPlanningController(
    private val gridMappingSystem: GridMappingSystem,
    private val robotRadius: Float = 0.3f
) {
    private val dStarLite = DStarLite(gridMappingSystem, robotRadius)
    private var currentGoal: Pair<Float, Float>? = null
    private var isAbsoluteGoal = true

    /**
     * Set absolute goal position
     */
    fun setAbsoluteGoal(goalX: Float, goalY: Float) {
        currentGoal = Pair(goalX, goalY)
        isAbsoluteGoal = true
    }

    /**
     * Set relative goal position (relative to current robot position)
     */
    fun setRelativeGoal(relativeX: Float, relativeY: Float, currentPosition: Pair<Float, Float>) {
        currentGoal = Pair(currentPosition.first + relativeX, currentPosition.second + relativeY)
        isAbsoluteGoal = false
    }

    /**
     * Update path planning with current robot data
     */
    fun updatePathPlanning(robotData: RobotData): Pair<Float, Float>? {
        val currentPosition = Pair(robotData.telemetry.odometryX, robotData.telemetry.odometryY)

        if (currentGoal == null) {
            return null
        }

        // Update relative goal if needed
        if (!isAbsoluteGoal) {
            // For relative goals, we need to maintain the relative offset
            // This would require storing the original relative offset
            // For simplicity, we'll treat all goals as absolute after setting
            isAbsoluteGoal = true
        }

        // Initialize D* Lite if not already initialized
        if (dStarLite.startNode == null) {
            dStarLite.initialize(currentPosition, currentGoal!!)
        } else {
            // Update start position and handle environment changes
            dStarLite.updateStartPosition(currentPosition)
            val changedNodes = dStarLite.getChangedNodesSinceLastPosition(currentPosition)
            dStarLite.handleEnvironmentChanges(changedNodes)
        }

        // Get next waypoint
        return dStarLite.getNextWaypoint()
    }

    /**
     * Get the complete planned path
     */
    fun getCompletePath(): List<Pair<Float, Float>> {
        return dStarLite.getCompletePath()
    }

    /**
     * Check if goal is reached
     */
    fun isGoalReached(currentPosition: Pair<Float, Float>, tolerance: Float = 0.1f): Boolean {
        val goal = currentGoal ?: return false
        val dx = currentPosition.first - goal.first
        val dy = currentPosition.second - goal.second
        return sqrt(dx * dx + dy * dy) <= tolerance
    }

    /**
     * Clear current goal and path
     */
    fun clearGoal() {
        currentGoal = null
        // Optionally reset D* Lite here
    }
}