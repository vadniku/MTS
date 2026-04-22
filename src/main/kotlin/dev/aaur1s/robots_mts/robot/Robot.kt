package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.control.angleToTarget
import dev.aaur1s.robots_mts.control.driveToPoint
import dev.aaur1s.robots_mts.control.rotateToAngle
import dev.aaur1s.robots_mts.math.DStarLite
import dev.aaur1s.robots_mts.math.GRID_RESOLUTION
import dev.aaur1s.robots_mts.math.Grid
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.degrees
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import dev.aaur1s.robots_mts.utils.distanceBetweenPoints
import dev.aaur1s.robots_mts.utils.logInfo
import dev.aaur1s.robots_mts.utils.logWarn
import dev.aaur1s.robots_mts.utils.normalizeToPI
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.async
import java.awt.Color
import java.awt.image.BufferedImage
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.max
import kotlin.math.tan

object Robot {
    const val IP = "127.0.0.1"
    const val CONTROL_PORT = 5555
    const val TELEMETRY_PORT = 5600

    const val LENGTH = .23f//m
    const val WIDTH = .19f//m

    val SIZE_IN_CELLS = ceil(max(LENGTH, WIDTH) / GRID_RESOLUTION).toInt()

    const val LIDAR_MIN = .02f
    const val LIDAR_MAX = 8f
    const val LIDAR_FOV = 90*PI/180 // radians

    const val TOLERANCE = 0.1f//m

    val reachedGoal get() = pathing.isGoalReached(TOLERANCE)

    val pathing = DStarLite()

    @field:Volatile
    var running = false
    @field:Volatile
    var driving = false
    @field:Volatile
    private var movementIter = 0

    @field:Volatile
    lateinit var data: RobotData
    val isDataInitialized: Boolean get() = this::data.isInitialized

    fun onDataChanged() {
        val data = data

        Grid.parseViaLidar(data)

        if (driving || !running) return

        CoroutineScope(Dispatchers.IO).async {
            driving = true

            val currentPosition = Pair(
                data.telemetry.odometryX,
                data.telemetry.odometryY,
            )

            pathing.updateStartPosition(currentPosition)
            pathing.handleEnvironmentChanges(pathing.getChangedNodesSinceLastPosition(currentPosition, 0.5f))
            val path = pathing.getPathOfDistance(preferredDistanceMeters = 0.12f)
            val nextPoint = path.lastOrNull()

            if (reachedGoal) {
                logInfo("[Pathing] Goal reached!")
                Robot.sendControlCommand(0f, 0f)
                running = false
            } else if (nextPoint != null) {
                if (movementIter == ((2*PI).radians / (LIDAR_FOV.radians/2 - 5.degrees) + 1).toInt()) {
                    logWarn("[Pathing] No path to goal found!")
                    Robot.sendControlCommand(0f, 0f)
                    running = false
                    return@async
                } else {
                    val targetAngle = angleToTarget(nextPoint.first, nextPoint.second)
                    val angleDiff = normalizeToPI(targetAngle - data.telemetry.odometryTh)
                    if (abs(angleDiff.degrees) > 40) {
                        logInfo("[Pathing] Next way point (${"%.2f, %.2f".format(nextPoint.first, nextPoint.second)})" +
                                " is out of view (${"%.2f".format(angleDiff.degrees)} degrees)" +
                                ", turning, iter=$movementIter")
                        rotateToAngle(targetAngle)
                        movementIter += 1
                    } else {
                        movementIter = 0
                        logInfo(
                            "[Pathing] Next waypoint: $nextPoint, distance: ${
                                distanceBetweenPoints(
                                    Pair(data.telemetry.odometryX, data.telemetry.odometryY),
                                    Pair(nextPoint.first, nextPoint.second)
                                )
                            }"
                        )
                        driveToPoint(nextPoint.first, nextPoint.second, TOLERANCE)
                    }
                }
            } else {
                logWarn("[Pathing] No path to goal found!")
                Robot.sendControlCommand(0f, 0f)
                running = false
            }
            driving = false
        }.start()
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

    fun render(): BufferedImage {
        val image = pathing.render()
        val telemetry = data.telemetry
        val pos = Grid.worldToGrid(telemetry.odometryX, telemetry.odometryY)

        val radius = SIZE_IN_CELLS/2
        for (dx in -radius..radius) {
            for (dy in -radius..radius) {
                image.setRGB(pos.second+dy, pos.first+dx, Color.BLACK.rgb)
            }
        }
        return image
    }
}