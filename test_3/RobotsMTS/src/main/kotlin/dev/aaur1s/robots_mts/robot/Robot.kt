package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.GridMappingSystem
import dev.aaur1s.robots_mts.utils.logInfo
import dev.aaur1s.robots_mts.utils.logWarn
import kotlinx.coroutines.delay
import kotlin.math.PI
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.sqrt

object Robot {
    const val IP = "127.0.0.1"
    const val CONTROL_PORT = 5555
    const val TELEMETRY_PORT = 5600

    var reachedGoal = false

    @field:Volatile
    lateinit var data: RobotData

    // Initialize mapping and navigation systems
    val gridMappingSystem = GridMappingSystem()
    val mappingController =  RobotMappingController(gridMappingSystem)
    val navigationController = RobotNavigationController(gridMappingSystem)

    // Movement control parameters
    private const val MAX_LINEAR_VELOCITY = 0.5f // m/s
    private const val MAX_ANGULAR_VELOCITY = 1.0f // rad/s
    private const val MOVEMENT_THRESHOLD = 0.05f // meters
    private const val ANGLE_THRESHOLD = 0.05f // radians
    private var isMoving = false
    @field:Volatile
    private var isRunning = false

    // Initialize the robot systems
    suspend fun initialize() {
        startTelemetryListener()
        mappingController.start()
        logInfo("Robot systems initialized")
    }

    suspend fun onDataReceived() {
        if (isRunning) return  // already moving, wait for stop

        mappingController.onRobotDataReceived(data)

        // Update navigation and check if we reached the goal
        val nextWaypoint = navigationController.onRobotDataReceived(data)
        reachedGoal = navigationController.isGoalReached()

        if (reachedGoal) {
            logInfo("Goal reached!")
            stopMovement()
        } else if (nextWaypoint != null) {
            logInfo("Next waypoint: $nextWaypoint")
            moveToWaypoint(nextWaypoint)
        } else {
            logWarn("No path to goal found!")
            stopMovement()
        }
    }

    // Set navigation goal (absolute coordinates)
    fun setGoalAbsolute(x: Float, y: Float) {
        navigationController.setNavigationGoal(x, y, true)
        reachedGoal = false
        isMoving = true
        logInfo("Set absolute goal: ($x, $y)")
    }

    // Set navigation goal (relative to current position)
    fun setGoalRelative(dx: Float, dy: Float) {
        navigationController.setNavigationGoal(dx, dy, false)
        reachedGoal = false
        isMoving = true
        logInfo("Set relative goal: ($dx, $dy) from current position")
    }

    // Get current path for visualization
    fun getCurrentPath(): List<Pair<Float, Float>> {
        return navigationController.getCurrentPath()
    }

    // Save current map image
    fun saveMapImage(filename: String = "occupancy_map.png") {
        mappingController.saveMapImage(filename)
    }

    // Save map image with robot position
    fun saveMapWithRobot(filename: String = "map_with_robot.png") {
        mappingController.saveMapImageWithRobot(data, filename)
    }

    // Print simple map representation
    fun printSimpleMap(width: Int = 50, height: Int = 50) {
        mappingController.printSimpleMap(width = width, height = height)
    }

    // Movement control function using suspend functions
    private suspend fun moveToWaypoint(waypoint: Pair<Float, Float>) {
        isRunning = true
        val currentX = data.telemetry.odometryX
        val currentY = data.telemetry.odometryY
        val currentAngle = data.telemetry.odometryTh

        // Calculate direction and distance to waypoint
        val dx = waypoint.first - currentX
        val dy = waypoint.second - currentY
        val distance = sqrt(dx * dx + dy * dy)
        val targetAngle = atan2(dy, dx)

        // Calculate angle difference
        var angleDiff = targetAngle - currentAngle

        // Normalize angle difference to [-π, π]
        while (angleDiff >= PI) angleDiff -= (2 * PI).toFloat()
        while (angleDiff <= -PI) angleDiff += (2 * PI).toFloat()

        // Control logic
        if (abs(angleDiff) > ANGLE_THRESHOLD) {
            // Rotate towards target angle first
            val angularVelocity = calculateAngularVelocity(angleDiff)
            val time = (angleDiff / angularVelocity * 1000).toLong()

            logInfo("Rotating: current=$currentAngle, target=$targetAngle, diff=${angleDiff}rad, velocity=${angularVelocity}rad/s, time=${time}s")
            turn(angularVelocity)

            delay(time)
            turn(0f)
            delay(2000)
        } else if (distance > MOVEMENT_THRESHOLD) {
            // Move forward towards waypoint
            val linearVelocity = calculateLinearVelocity(distance)
            val time = (distance / linearVelocity * 1000).toLong()

            logInfo("Moving forward: distance=${distance}m, velocity=${linearVelocity}m/s, time=${time}s")
            move(linearVelocity)

            delay(time)
            move(0f)
            delay(2000)
        } else {
            // Very close to waypoint, stop
            stopMovement()
        }
        isRunning = false
    }

    // Calculate angular velocity based on angle difference (proportional control)
    private fun calculateAngularVelocity(angleDiff: Float): Float {
        // Proportional gain
        val kp = 2.0f

        // Calculate velocity with saturation
        var velocity = kp * angleDiff

        // Limit maximum angular velocity
        velocity = velocity.coerceIn(-MAX_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY)

        // Ensure minimum velocity for small angles
        if (abs(velocity) < 0.1f && abs(angleDiff) > 0.01f) {
            velocity = if (angleDiff > 0) 0.1f else -0.1f
        }

        return velocity
    }

    // Calculate linear velocity based on distance (proportional control)
    private fun calculateLinearVelocity(distance: Float): Float {
        // Proportional gain
        val kp = 1.0f

        // Calculate velocity with saturation
        var velocity = kp * distance

        // Limit maximum linear velocity
        velocity = velocity.coerceIn(-MAX_LINEAR_VELOCITY, MAX_LINEAR_VELOCITY)

        // Ensure minimum velocity for small distances
        if (abs(velocity) < 0.1f && distance > 0.02f) {
            velocity = 0.1f
        }

        return velocity
    }

    // Stop all movement
    suspend fun stopMovement() {
        if (isMoving) {
            logInfo("Stopping movement")
            move(0f)
            turn(0f)
            isMoving = false
            // Small delay to ensure stop command is processed
            delay(2000)
        }
    }

    // Emergency stop function
    suspend fun emergencyStop() {
        logWarn("EMERGENCY STOP!")
        move(0f)
        turn(0f)
        isMoving = false
        reachedGoal = true
    }

    // Check if robot is currently moving
    fun isMoving(): Boolean = isMoving

    // Get current movement status
    fun getMovementStatus(): String {
        return if (isMoving) {
            if (reachedGoal) "Moving to goal" else "Goal reached"
        } else {
            "Stopped"
        }
    }
}