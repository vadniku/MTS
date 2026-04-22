package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.DStarLite
import dev.aaur1s.robots_mts.math.GRID_RESOLUTION
import dev.aaur1s.robots_mts.math.Grid
import dev.aaur1s.robots_mts.utils.logInfo
import dev.aaur1s.robots_mts.utils.logWarn
import kotlin.math.ceil
import kotlin.math.max

object Robot {
    const val IP = "127.0.0.1"
    const val CONTROL_PORT = 5555
    const val TELEMETRY_PORT = 5600

    const val LENGTH = .23f//m
    const val WIDTH = .19f//m

    val SIZE_IN_CELLS = ceil(max(LENGTH, WIDTH) / GRID_RESOLUTION).toInt()

    const val LIDAR_MIN = .1f
    const val LIDAR_MAX = 8f

    val reachedGoal get() = pathing.isGoalReached(0.1f)

    val pathing = DStarLite()
    var running = false

    @field:Volatile
    lateinit var data: RobotData

    suspend fun onDataChanged() {
        if (!running) return

        data.let {
            Grid.parseViaLidar(it)

            val currentPosition = Pair(
                it.telemetry.odometryX,
                it.telemetry.odometryY,
            )

            pathing.updateStartPosition(currentPosition)
            pathing.handleEnvironmentChanges(pathing.getChangedNodesSinceLastPosition(currentPosition))
            val nextPoint = pathing.getNextWaypoint()

            if (reachedGoal) {
                logInfo("Goal reached!")
                stop()
                running = false
            } else if (nextPoint != null) {
                logInfo("Next waypoint: $nextPoint")
                moveToPoint(nextPoint, it)
            } else {
                logWarn("No path to goal found!")
                stop()
                running = false
            }
        }
    }

    fun startTask(targetWorldX: Float, targetWorldY: Float) {
        data.let { (telemetry, lidar) ->
            pathing.initialize(
                Pair(telemetry.odometryX, telemetry.odometryY),
                Pair(targetWorldX, targetWorldY)
            )
            running = true
        }
    }
}