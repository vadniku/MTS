package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.utils.logError
import dev.aaur1s.robots_mts.utils.logInfo
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.Job
import kotlinx.coroutines.delay
import kotlinx.coroutines.isActive
import kotlinx.coroutines.launch

class RobotController {
    private val scope = CoroutineScope(Dispatchers.IO)
    private var navigationJob: Job? = null

    // Start navigation to goal
    fun startNavigationToGoal(goalX: Float, goalY: Float, isAbsolute: Boolean = true) {
        navigationJob?.cancel() // Cancel previous navigation

        navigationJob = scope.launch {
            // Set the goal
            if (isAbsolute) {
                Robot.setGoalAbsolute(goalX, goalY)
            } else {
                Robot.setGoalRelative(goalX, goalY)
            }

            // Main navigation loop
            while (isActive && !Robot.reachedGoal) {
                try {
                    // This would be called when new data arrives
                    // In real implementation, you'd wait for actual data
                    Robot.onDataReceived()
                    delay(100) // Simulate data arrival rate
                } catch (e: Exception) {
                    logError("Navigation error: ${e.message}")
                    Robot.emergencyStop()
                    break
                }
            }

            logInfo("Navigation completed")
        }
    }

    // Stop navigation
    fun stopNavigation() {
        navigationJob?.cancel()
        scope.launch {
            Robot.stopMovement()
        }
    }

    // Emergency stop
    fun emergencyStop() {
        navigationJob?.cancel()
        scope.launch {
            Robot.emergencyStop()
        }
    }
}