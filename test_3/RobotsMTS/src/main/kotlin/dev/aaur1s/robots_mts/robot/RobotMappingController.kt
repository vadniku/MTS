package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.GridMappingSystem
import dev.aaur1s.robots_mts.utils.logError
import dev.aaur1s.robots_mts.utils.logInfo
import java.awt.image.BufferedImage
import java.io.File
import javax.imageio.ImageIO

class RobotMappingController(
    private val gridMappingSystem: GridMappingSystem = GridMappingSystem()
) {
    private var isRunning = false

    /**
     * Start processing robot data updates
     */
    fun start() {
        isRunning = true
        logInfo("Grid mapping system started")
    }

    /**
     * Stop processing
     */
    fun stop() {
        isRunning = false
        logInfo("Grid mapping system stopped")
    }

    /**
     * Handle incoming robot data (call this when you receive new data)
     */
    fun onRobotDataReceived(robotData: RobotData) {
        if (!isRunning) return

        try {
            gridMappingSystem.updateGrid(robotData)
        } catch (e: Exception) {
            logError("Error processing robot data: ${e.message}")
        }
    }

    /**
     * Get the current occupancy grid
     */
    fun getCurrentMap(): Array<FloatArray> {
        return gridMappingSystem.getGrid()
    }

    /**
     * Reset the mapping
     */
    fun resetMap() {
        gridMappingSystem.resetGrid()
    }


    /**
     * Save current map as an image file
     */
    fun saveMapImage(filename: String = "occupancy_map.png") {
        gridMappingSystem.saveMapImage(filename)
    }

    /**
     * Generate map image with current robot position
     */
    fun generateMapImageWithRobot(robotData: RobotData): BufferedImage {
        return gridMappingSystem.generateMapImageWithRobot(
            robotData.telemetry.odometryX,
            robotData.telemetry.odometryY,
            robotData.telemetry.odometryTh
        )
    }

    /**
     * Save map image with robot position
     */
    fun saveMapImageWithRobot(robotData: RobotData, filename: String = "map_with_robot.png") {
        try {
            val image = generateMapImageWithRobot(robotData)
            ImageIO.write(image, "png", File(filename))
            logInfo("Map with robot saved to $filename")
        } catch (e: Exception) {
            logError("Error saving map image with robot: ${e.message}")
        }
    }

    fun printSimpleMap(grid: Array<FloatArray> = this.gridMappingSystem.getGrid(), width: Int = 50, height: Int = 50) {
        val stepX = grid.size / width
        val stepY = grid[0].size / height

        for (y in 0 until height step stepY) {
            for (x in 0 until width step stepX) {
                val occupancy = grid[y][x]
                val char = when {
                    occupancy < 0 -> '░' // Unknown (gray)
                    occupancy == 0f -> ' ' // Free (white)
                    occupancy < 0.3f -> '·' // Light occupied
                    occupancy < 0.6f -> '○' // Medium occupied
                    else -> '●' // Heavy occupied
                }
                print(char)
            }
            println()
        }
    }
}