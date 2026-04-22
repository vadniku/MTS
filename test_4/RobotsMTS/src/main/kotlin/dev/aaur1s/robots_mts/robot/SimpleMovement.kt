package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import dev.aaur1s.robots_mts.math.geometry.Vector2
import dev.aaur1s.robots_mts.utils.logInfo
import dev.aaur1s.robots_mts.utils.normalizeToPI
import kotlin.math.abs
import kotlin.math.atan2

private const val LINEAR_KP = 1.0f
private const val ANGULAR_KP = 2.0f
private const val MAX_LINEAR_VELOCITY = 0.5f // m/s
private const val MAX_ANGULAR_VELOCITY = 1.0f // rad/s
private const val MOVEMENT_THRESHOLD = 0.05f // meters
private const val ANGLE_THRESHOLD = 0.05f // radians

suspend fun Robot.moveToPoint(point: Pair<Float, Float>, currentData: RobotData) {
    val originToPoint = Vector2(
        point.first,
        point.second,
    )
    val originToRobot = Vector2(
        currentData.telemetry.odometryX,
        currentData.telemetry.odometryY,
    )
    val robotAngle = currentData.telemetry.odometryTh

    val robotToPoint = originToPoint - originToRobot

    val distance = robotToPoint.length()
    val targetAngle = atan2(robotToPoint.y, robotToPoint.x).radians
    val angleDiff = normalizeToPI(targetAngle - robotAngle)

    if (abs(angleDiff.radians) > ANGLE_THRESHOLD) {
        val angularVelocity = calculateAngularVelocity(angleDiff.radians.toFloat())

        logInfo("[Rotating] current=$robotAngle, target=$targetAngle, diff=${angleDiff}rad, velocity=${angularVelocity}rad/s")
        Robot.turn(angularVelocity)
    } else if (distance > MOVEMENT_THRESHOLD) {
        val linearVelocity = calculateLinearVelocity(distance)

        logInfo("[Moving] distance=${distance}m, velocity=${linearVelocity}m/s")
        move(linearVelocity)
    } else {
        stop()
    }
}

private fun calculateAngularVelocity(angleDiff: Float): Float {
    var velocity = ANGULAR_KP * angleDiff

    velocity = velocity.coerceIn(-MAX_ANGULAR_VELOCITY, MAX_ANGULAR_VELOCITY)

    if (abs(velocity) < 0.1f && abs(angleDiff) > 0.01f) {
        velocity = if (angleDiff > 0) 0.1f else -0.1f
    }

    return velocity
}

// Calculate linear velocity based on distance (proportional control)
private fun calculateLinearVelocity(distance: Float): Float {
    var velocity = LINEAR_KP * distance

    velocity = velocity.coerceIn(-MAX_LINEAR_VELOCITY, MAX_LINEAR_VELOCITY)

    if (abs(velocity) < 0.1f && distance > 0.02f) {
        velocity = 0.1f
    }

    return velocity
}

suspend fun Robot.turn(angularVelocity: Float) {
    sendControlCommand(0f, -angularVelocity)
}

suspend fun Robot.move(linearVelocity: Float) {
    sendControlCommand(linearVelocity, 0f)
}

suspend fun Robot.stop() {
    sendControlCommand(0f, 0f)
}