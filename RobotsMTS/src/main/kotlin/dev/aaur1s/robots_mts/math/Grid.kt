package dev.aaur1s.robots_mts.math

import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import dev.aaur1s.robots_mts.robot.LIDAR_FOV
import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.RobotData
import java.awt.Color
import java.awt.image.BufferedImage
import kotlin.math.abs
import kotlin.math.ceil
import kotlin.math.cos
import kotlin.math.exp
import kotlin.math.sin

// Constants for probabilistic mapping
private const val LOG_ODDS_OCCUPIED = 0.85f
private const val LOG_ODDS_FREE = -0.4f
private const val MAX_LOG_ODDS = 100f
private const val MIN_LOG_ODDS = -100f

const val GRID_RESOLUTION: Float = 0.1f//m/cell
const val GRID_RADIUS = 50f//m
val GRID_SIZE = ceil(GRID_RADIUS / GRID_RESOLUTION).toInt()//cells


object Grid {
    // 2D grid representing occupancy (0 = free, 1 = occupied, -1 = unknown)
    private val occupancyGrid = Array(GRID_SIZE) { FloatArray(GRID_SIZE) { -1f } }

    // Log-odds representation for probabilistic updates
    private val logOddsGrid = Array(GRID_SIZE) { FloatArray(GRID_SIZE) { 0f } }

    fun parseViaLidar(data: RobotData) {
        val (telemetry, lidar) = data
        val (odometryX, odometryY, odometryTh) = telemetry

        // LiDAR configuration - N points across FOV
        val startAngle = -LIDAR_FOV / 2
        val angleIncrement = LIDAR_FOV / (lidar.n - 1)

        val robotGridX = worldToGrid(odometryX)
        val robotGridY = worldToGrid(odometryY)

        runCatching {
            for (angleIndex in 0 until lidar.n) {
                val distance = lidar[angleIndex]

                // Skip invalid measurements
                if (distance < Robot.LIDAR_MIN || distance > Robot.LIDAR_MAX) continue

                // Calculate beam angle relative to robot's heading
                val beamAngleRelative = startAngle + angleIndex * angleIncrement

                // Convert to world coordinates by adding robot's heading
                val beamAngleWorld = odometryTh + beamAngleRelative.radians

                // Calculate endpoint of the lidar beam in world coordinates
                val endX = odometryX + distance * cos(beamAngleWorld.radians)
                val endY = odometryY + distance * sin(beamAngleWorld.radians)

                // Convert endpoint to grid coordinates
                val endGridX = worldToGrid(endX.toFloat())
                val endGridY = worldToGrid(endY.toFloat())

                // Update grid using Bresenham's line algorithm
                updateGridLine(robotGridX, robotGridY, endGridX, endGridY)
            }
        }.onFailure {
            println("Lidar parsing error: $it")
        }
    }

    // Update grid cells along a line using Bresenham's algorithm
    private fun updateGridLine(startX: Int, startY: Int, endX: Int, endY: Int) {
        val dx = abs(endX - startX)
        val dy = abs(endY - startY)
        val sx = if (startX < endX) 1 else -1
        val sy = if (startY < endY) 1 else -1
        var err = dx - dy

        var currentX = startX
        var currentY = startY

        while (true) {
            // Check if we're within grid bounds
            if (isInGrid(currentX, currentY)) {
                if (currentX == endX && currentY == endY) {
                    // Endpoint - occupied cell
                    updateCellProbability(currentX, currentY, true)
                } else {
                    // Free space along the beam
                    updateCellProbability(currentX, currentY, false)
                }
            }

            if (currentX == endX && currentY == endY) break

            val e2 = 2 * err
            if (e2 > -dy) {
                err -= dy
                currentX += sx
            }
            if (e2 < dx) {
                err += dx
                currentY += sy
            }
        }
    }

    private fun updateCellProbability(x: Int, y: Int, isOccupied: Boolean) {
        val updateValue = if (isOccupied) LOG_ODDS_OCCUPIED else LOG_ODDS_FREE

        logOddsGrid[y][x] = (logOddsGrid[y][x] + updateValue).coerceIn(MIN_LOG_ODDS, MAX_LOG_ODDS)

        // Convert log-odds back to probability for occupancy grid
        occupancyGrid[y][x] = 1.0f - (1.0f / (1.0f + exp(logOddsGrid[y][x])))
    }

    // Assuming grid center is at (0,0) in world coordinates
    fun worldToGrid(worldCoord: Float) = (GRID_SIZE / 2 + (worldCoord / GRID_RESOLUTION)).toInt()
    fun worldToGrid(worldCoordX: Float, worldCoordY: Float) = Pair(worldToGrid(worldCoordX), worldToGrid(worldCoordY))
    fun worldToGrid(worldCoords: Pair<Float, Float>) = worldToGrid(worldCoords.first, worldCoords.second)
    fun gridToWorld(gridCoord: Int): Float = (gridCoord + 0.5f - GRID_SIZE / 2) * GRID_RESOLUTION
    fun gridToWorld(gridCoordX: Int, gridCoordY: Int) = Pair(gridToWorld(gridCoordX), gridToWorld(gridCoordY))
    fun gridToWorld(gridCoords: Pair<Int, Int>) = gridToWorld(gridCoords.first, gridCoords.second)

    fun isInGrid(x: Int, y: Int): Boolean = x in 0 until GRID_SIZE && y in 0 until GRID_SIZE

    fun getOccupancy(x: Int, y: Int): Float = if (isInGrid(x, y)) occupancyGrid[y][x] else -1f

    fun render(): BufferedImage {
        val image = BufferedImage(GRID_SIZE, GRID_SIZE, BufferedImage.TYPE_INT_ARGB)
        val graphics = image.createGraphics()

        for (y in 0 until GRID_SIZE) {
            for (x in 0 until GRID_SIZE) {
                val occupancy = occupancyGrid[y][x]
                val color = when {
                    occupancy < 0 -> Color.GRAY // Unknown
                    occupancy == 0f -> Color.WHITE // Free
                    else -> {
                        // Gradient from white to blue for occupied (0.0-1.0)
                        val blueIntensity = (occupancy * 255).toInt().coerceIn(0, 255)
                        Color(255 - blueIntensity, 255 - blueIntensity, 255)
                    }
                }
                image.setRGB(x, y, color.rgb)
            }
        }

        graphics.dispose()
        return image
    }
}