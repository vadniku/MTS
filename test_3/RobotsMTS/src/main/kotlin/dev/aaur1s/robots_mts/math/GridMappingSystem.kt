package dev.aaur1s.robots_mts.math

import dev.aaur1s.robots_mts.robot.RobotData
import dev.aaur1s.robots_mts.utils.logError
import dev.aaur1s.robots_mts.utils.logInfo
import java.awt.Color
import java.awt.image.BufferedImage
import java.io.File
import javax.imageio.ImageIO

// Constants for probabilistic mapping
private const val LOG_ODDS_OCCUPIED = 0.85f
private const val LOG_ODDS_FREE = -0.4f
private const val MAX_LOG_ODDS = 100f
private const val MIN_LOG_ODDS = -100f

const val GRID_SIZE: Int = 1000  // Grid size in cells (e.g., 1000x1000)
const val GRID_RESOLUTION: Float = 0.05f  // Meters per cell (5cm resolution)


class GridMappingSystem() {
    // 2D grid representing occupancy (0 = free, 1 = occupied, -1 = unknown)
    private val occupancyGrid = Array(GRID_SIZE) { FloatArray(GRID_SIZE) { -1f } }

    // Log-odds representation for probabilistic updates
    private val logOddsGrid = Array(GRID_SIZE) { FloatArray(GRID_SIZE) { 0f } }

    // Previous robot position for motion compensation (optional)
    private var previousPosition: Pair<Float, Float>? = null

    /**
     * Update the grid with new robot data
     */
    fun updateGrid(robotData: RobotData) {
        val telemetry = robotData.telemetry
        val lidar = robotData.lidar

        // Convert robot position to grid coordinates
        val robotGridX = worldToGrid(telemetry.odometryX)
        val robotGridY = worldToGrid(telemetry.odometryY)

        // Process each lidar measurement
        val totalAngles = lidar.distances.size
        val angleIncrement = (2 * Math.PI) / totalAngles

        for (angleIndex in 0 until totalAngles) {
            val distance = lidar.distances[angleIndex]

            // Skip invalid measurements (out of range or too close)
            if (distance <= 0.1f || distance > 8.0f) continue

            // Calculate beam angle in world coordinates
            val beamAngleWorld = telemetry.odometryTh + (angleIndex * angleIncrement).toFloat()

            // Calculate endpoint of the lidar beam in world coordinates
            val endX = telemetry.odometryX + distance * cos(beamAngleWorld)
            val endY = telemetry.odometryY + distance * sin(beamAngleWorld)

            // Convert endpoint to grid coordinates
            val endGridX = worldToGrid(endX)
            val endGridY = worldToGrid(endY)

            // Update grid using Bresenham's line algorithm
            updateGridLine(robotGridX, robotGridY, endGridX, endGridY)
        }

        // Update previous position for next iteration
        previousPosition = Pair(telemetry.odometryX, telemetry.odometryY)
    }

    /**
     * Update grid cells along a line using Bresenham's algorithm
     */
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

    /**
     * Update cell probability using log-odds
     */
    private fun updateCellProbability(x: Int, y: Int, isOccupied: Boolean) {
        val updateValue = if (isOccupied) LOG_ODDS_OCCUPIED else LOG_ODDS_FREE

        logOddsGrid[y][x] = (logOddsGrid[y][x] + updateValue).coerceIn(MIN_LOG_ODDS, MAX_LOG_ODDS)

        // Convert log-odds back to probability for occupancy grid
        occupancyGrid[y][x] = 1.0f - (1.0f / (1.0f + exp(logOddsGrid[y][x])))
    }

    /**
     * Convert world coordinates to grid coordinates
     */
    fun worldToGrid(worldCoord: Float): Int {
        // Assuming grid center is at (0,0) in world coordinates
        val gridCenter = GRID_SIZE / 2
        return (gridCenter + (worldCoord / GRID_RESOLUTION)).toInt()
    }

    /**
     * Convert grid coordinates to world coordinates
     */
    fun gridToWorld(gridCoord: Int): Float {
        val gridCenter = GRID_SIZE / 2
        return (gridCoord - gridCenter) * GRID_RESOLUTION
    }

    /**
     * Check if grid coordinates are within bounds
     */
    fun isInGrid(x: Int, y: Int): Boolean {
        return x in 0 until GRID_SIZE && y in 0 until GRID_SIZE
    }

    /**
     * Get occupancy value at specific grid coordinates
     */
    fun getOccupancy(x: Int, y: Int): Float {
        return if (isInGrid(x, y)) occupancyGrid[y][x] else -1f
    }

    /**
     * Get occupancy value at specific world coordinates
     */
    fun getOccupancyAtWorld(x: Float, y: Float): Float {
        val gridX = worldToGrid(x)
        val gridY = worldToGrid(y)
        return getOccupancy(gridX, gridY)
    }

    /**
     * Reset the grid to unknown state
     */
    fun resetGrid() {
        for (y in 0 until GRID_SIZE) {
            for (x in 0 until GRID_SIZE) {
                occupancyGrid[y][x] = -1f
                logOddsGrid[y][x] = 0f
            }
        }
    }

    /**
     * Get the entire occupancy grid (for visualization or processing)
     */
    fun getGrid(): Array<FloatArray> {
        return occupancyGrid
    }

    /**
     * Generate a BufferedImage from the occupancy grid
     */
    fun generateMapImage(): BufferedImage {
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

    /**
     * Save the map image to a file
     */
    fun saveMapImage(filename: String = "occupancy_map.png") {
        try {
            val image = generateMapImage()
            ImageIO.write(image, "png", File(filename))
            logInfo("Map saved to $filename")
        } catch (e: Exception) {
            logError("Error saving map image: ${e.message}")
        }
    }

    /**
     * Generate map image with robot position and orientation
     */
    fun generateMapImageWithRobot(robotX: Float, robotY: Float, robotTh: Float): BufferedImage {
        val image = generateMapImage()
        val graphics = image.createGraphics()

        // Convert robot position to grid coordinates
        val robotGridX = worldToGrid(robotX)
        val robotGridY = worldToGrid(robotY)

        // Draw robot position (red circle)
        graphics.color = Color.RED
        graphics.fillOval(robotGridX - 3, robotGridY - 3, 6, 6)

        // Draw robot orientation (red line)
        val lineLength = 20
        val endX = robotGridX + (lineLength * cos(robotTh)).toInt()
        val endY = robotGridY + (lineLength * sin(robotTh)).toInt()
        graphics.drawLine(robotGridX, robotGridY, endX, endY)

        graphics.dispose()
        return image
    }

    // Helper trigonometric functions
    private fun cos(angle: Float): Float = kotlin.math.cos(angle)
    private fun sin(angle: Float): Float = kotlin.math.sin(angle)
    private fun exp(value: Float): Float = kotlin.math.exp(value)
    private fun abs(value: Int): Int = kotlin.math.abs(value)
}