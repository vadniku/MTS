package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.GridMappingSystem
import dev.aaur1s.robots_mts.math.PathPlanningController
import dev.aaur1s.robots_mts.utils.logInfo
import kotlin.collections.get
import kotlin.compareTo

private const val PATH_UPDATE_INTERVAL = 1000 // ms

// Enhanced navigation controller with obstacle avoidance
class RobotNavigationController(
    private val gridMappingSystem: GridMappingSystem,
    private val pathPlanningController: PathPlanningController = PathPlanningController(gridMappingSystem)
) {
    private var currentRobotData: RobotData? = null
    private var lastPathUpdateTime = 0L

    /**
     * Handle incoming robot data and update navigation
     */
    fun onRobotDataReceived(robotData: RobotData): Pair<Float, Float>? {
        currentRobotData = robotData
        gridMappingSystem.updateGrid(robotData)

        val currentTime = System.currentTimeMillis()
        if (currentTime - lastPathUpdateTime >= PATH_UPDATE_INTERVAL) {
            lastPathUpdateTime = currentTime
            return pathPlanningController.updatePathPlanning(robotData)
        }

        // Return cached waypoint if not time to update yet
        return getCurrentWaypoint()
    }

    /**
     * Get current waypoint from the path
     */
    private fun getCurrentWaypoint(): Pair<Float, Float>? {
        val path = pathPlanningController.getCompletePath()
        if (path.size > 1) {
            return path[1] // Return the next waypoint (skip current position)
        }
        return null
    }

    /**
     * Set navigation goal
     */
    fun setNavigationGoal(goalX: Float, goalY: Float, isAbsolute: Boolean = true) {
        val currentPosition = currentRobotData?.telemetry?.let {
            Pair(it.odometryX, it.odometryY)
        } ?: Pair(0f, 0f)

        if (isAbsolute) {
            pathPlanningController.setAbsoluteGoal(goalX, goalY)
        } else {
            pathPlanningController.setRelativeGoal(goalX, goalY, currentPosition)
        }

        lastPathUpdateTime = System.currentTimeMillis()
    }

    /**
     * Check if goal is reached with tolerance
     */
    fun isGoalReached(tolerance: Float = 0.1f): Boolean {
        val currentPosition = currentRobotData?.telemetry?.let {
            Pair(it.odometryX, it.odometryY)
        } ?: return false

        return pathPlanningController.isGoalReached(currentPosition, tolerance)
    }

    /**
     * Get current path
     */
    fun getCurrentPath(): List<Pair<Float, Float>> {
        return pathPlanningController.getCompletePath()
    }

    /**
     * Check if path is valid (no obstacles blocking the way)
     */
    fun isPathValid(): Boolean {
        val path = getCurrentPath()
        if (path.size < 2) return false

        // Check if any point in the path is blocked
        for (point in path) {
            val occupancy = gridMappingSystem.getOccupancyAtWorld(point.first, point.second)
            if (occupancy > 0.7f) { // Occupied threshold
                return false
            }
        }

        return true
    }
}