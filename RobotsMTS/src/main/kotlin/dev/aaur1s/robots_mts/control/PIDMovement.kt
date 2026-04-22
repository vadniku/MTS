package dev.aaur1s.robots_mts.control

import dev.aaur1s.robots_mts.math.geometry.Angle
import dev.aaur1s.robots_mts.math.geometry.Vector2
import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.sendControlCommand
import dev.aaur1s.robots_mts.utils.normalizeToPI

import kotlinx.coroutines.delay

import kotlin.math.abs

private const val dt = 600L //ms

// --- Поворот на цель ---
suspend fun Robot.rotateToAngle(targetAngle: Angle) {
    val maxRotation = 1f
    val kP = 1.5
    while (true) {
        val robotTh = data.telemetry.odometryTh
        val angleDiff = normalizeToPI(targetAngle - robotTh)

        if (abs(angleDiff.radians) < 0.1) break  // ~6° достаточный порог

        println("Rotate: Ang=${"%.3f".format(robotTh.radians)} Diff=${"%.3f".format(angleDiff.radians)}")

        val rotation = (angleDiff * kP).radians.coerceIn(-maxRotation.toDouble(), maxRotation.toDouble()).toFloat()
        sendControlCommand(0f, rotation)
        delay(dt)
    }
    sendControlCommand(0f, 0f)
}

// --- Движение прямо с подруливанием ---
suspend fun Robot.driveStraightToPoint(targetX: Float, targetY: Float, tolerance: Float = 0.05f) {
    val kP = 2.0f
    val maxRotation = 0.4f
    val maxForward = 0.3f
    val minForward = 0.08f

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

        println(
            "Drive: X=${"%.3f".format(originToRobot.x)} " +
                    "Y=${"%.3f".format(originToRobot.y)} " +
                    "Dist=${"%.3f".format(dist)} " +
                    "Ang=${"%.3f".format(robotTh.radians)} " +
                    "Diff=${"%.3f".format(angleDiff.radians)}"
        )

        sendControlCommand(forward, rotation)
        delay(dt)
    }

    sendControlCommand(0f, 0f)
}

// --- Движение по координатам ---
suspend fun Robot.driveToPoint(targetX: Float, targetY: Float, tolerance: Float = 0.05f) {
    val originToRobot = Vector2(data.telemetry.odometryX, data.telemetry.odometryY)
    val originToTarget = Vector2(targetX, targetY)
    val robotToTarget = originToTarget - originToRobot
    val targetAngle = robotToTarget.angle()

    rotateToAngle(targetAngle)
    driveStraightToPoint(targetX, targetY, tolerance)
}

