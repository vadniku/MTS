package dev.aaur1s.robots_mts.control

import dev.aaur1s.robots_mts.math.geometry.Angle
import dev.aaur1s.robots_mts.math.geometry.Vector2
import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.Robot.data
import dev.aaur1s.robots_mts.robot.sendControlCommand
import dev.aaur1s.robots_mts.utils.logDebug
import dev.aaur1s.robots_mts.utils.normalizeToPI

import kotlinx.coroutines.delay

import kotlin.math.abs
import kotlin.math.max

private const val dt = 50L //ms

// --- Поворот на цель ---
suspend fun Robot.rotateToAngle(targetAngle: Angle) {
    val maxRotation = 1f
    val minRotation = 0.1f
    val kP = 1.5
    while (true) {
        val robotTh = data.telemetry.odometryTh
        val angleDiff = normalizeToPI(targetAngle - robotTh)

        if (abs(angleDiff.radians) < 0.1) break  // ~6° достаточный порог
        var rotation = (angleDiff * kP).radians.coerceIn(-maxRotation.toDouble(), maxRotation.toDouble()).toFloat()
        rotation = (if (rotation>0) 1 else -1) * max(minRotation, abs(rotation))
        logDebug("[Rotate] Ang=${"%.3f".format(robotTh.radians)} Diff=${"%.3f".format(angleDiff.radians)} Rotation=${"%.3f".format(rotation)}")

        sendControlCommand(0f, rotation)
        delay(dt)
    }
}

// --- Движение прямо с подруливанием ---
suspend fun Robot.driveStraightToPoint(targetX: Float, targetY: Float, tolerance: Float = 0.05f) {
    val kP = 2.0f
    val maxRotation = 0.4f
    val maxForward = 0.3f
    val minForward = 0.1f

    val originToTarget = Vector2(targetX, targetY)
    while (true) {
        val telemetry = data.telemetry
        val originToRobot = Vector2(telemetry.odometryX, telemetry.odometryY)
        val robotTh = telemetry.odometryTh

        val robotToTarget = originToTarget - originToRobot
        val dist = robotToTarget.length()

        if (dist < tolerance) break

        val desiredAngle = robotToTarget.angle()
        val angleDiff = normalizeToPI(desiredAngle - robotTh)

        val rotation = (angleDiff * kP).radians.coerceIn(-maxRotation.toDouble(), maxRotation.toDouble()).toFloat()
        val forward = dist.coerceIn(minForward, maxForward)

        logDebug(
            "[Drive] X=${"%.3f".format(originToRobot.x)} " +
                    "Y=${"%.3f".format(originToRobot.y)} " +
                    "Dist=${"%.3f".format(dist)} " +
                    "Ang=${"%.3f".format(robotTh.radians)} " +
                    "Diff=${"%.3f".format(angleDiff.radians)} " +
                    "Rotation=${"%.3f".format(rotation)} " +
                    "Forward=${"%.3f".format(forward)} "
        )

        sendControlCommand(forward, rotation)
        delay(dt)
    }
}

fun angleToTarget(targetX: Float, targetY: Float): Angle {
    val originToRobot = Vector2(data.telemetry.odometryX, data.telemetry.odometryY)
    val originToTarget = Vector2(targetX, targetY)
    val robotToTarget = originToTarget - originToRobot
    val targetAngle = robotToTarget.angle()
    return targetAngle
}

// --- Движение по координатам ---
suspend fun Robot.driveToPoint(targetX: Float, targetY: Float, tolerance: Float = 0.05f) {
    rotateToAngle(angleToTarget(targetX, targetY))
    driveStraightToPoint(targetX, targetY, tolerance)
}

