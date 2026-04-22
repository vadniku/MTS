package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.control.driveToPoint
import dev.aaur1s.robots_mts.control.rotateToAngle
import dev.aaur1s.robots_mts.math.DStarLite
import dev.aaur1s.robots_mts.math.GRID_RESOLUTION
import dev.aaur1s.robots_mts.math.Grid
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.degrees
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import dev.aaur1s.robots_mts.utils.distanceBetweenPoints
import dev.aaur1s.robots_mts.utils.logDebug
import dev.aaur1s.robots_mts.utils.logInfo
import dev.aaur1s.robots_mts.utils.logWarn
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.async
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlin.math.ceil
import kotlin.math.max

object Robot {
    const val IP = "127.0.0.1"
    const val CONTROL_PORT = 5555
    const val TELEMETRY_PORT = 5600

    const val LENGTH = .23f//m
    const val WIDTH = .19f//m

    val SIZE_IN_CELLS = ceil(max(LENGTH, WIDTH) / GRID_RESOLUTION).toInt()

    const val LIDAR_MIN = .02f
    const val LIDAR_MAX = 8f

    const val TOLERANCE = 0.1f//m

    val reachedGoal get() = pathing.isGoalReached(TOLERANCE)

    val pathing = DStarLite()

    @field:Volatile
    var running = false
    @field:Volatile
    var driving = false

    @field:Volatile
    lateinit var data: RobotData
    val isDataInitialized: Boolean get() = this::data.isInitialized

    fun onDataChanged() {
        val data = data

        CoroutineScope(Dispatchers.IO).async {
            Grid.parseViaLidar(data)
        }.start()

        if (driving || !running) return

        CoroutineScope(Dispatchers.IO).async {
            driving = true

            val currentPosition = Pair(
                data.telemetry.odometryX,
                data.telemetry.odometryY,
            )

            pathing.updateStartPosition(currentPosition)
            pathing.handleEnvironmentChanges(pathing.getChangedNodesSinceLastPosition(currentPosition, 0.5f))
            val path = pathing.getPathOfDistance(preferredDistanceMeters = 0.3f)
            val nextPoint = path.lastOrNull()

            if (reachedGoal) {
                logInfo("[Pathing] Goal reached!")
                Robot.sendControlCommand(0f, 0f)
                running = false
            } else if (nextPoint != null) {
                logDebug("Len of path: ${distanceBetweenPoints(
                    Pair(data.telemetry.odometryX, data.telemetry.odometryY),
                    Pair(nextPoint.first, nextPoint.second)
                )}")
                logInfo("[Pathing] Next waypoint: $nextPoint")
                driveToPoint(nextPoint.first, nextPoint.second, TOLERANCE)
            } else {
                logWarn("[Pathing] No path to goal found!")
                Robot.sendControlCommand(0f, 0f)
                running = false
            }
            driving = false
        }.start()
    }

    suspend fun scanAround(dt: Long = 500) {
        delay(dt)
        val initialAngle = data.telemetry.odometryTh
        for (angle in 0..360 step 45) {
            rotateToAngle(initialAngle + angle.degrees)
            delay(dt)
            Grid.parseViaLidar(data)
            delay(dt)
        }
    }

    fun startTask(targetWorldX: Float, targetWorldY: Float) {
        data.telemetry.let {
            pathing.initialize(
                Pair(it.odometryX, it.odometryY),
                Pair(targetWorldX, targetWorldY)
            )
            running = true
        }
    }
}