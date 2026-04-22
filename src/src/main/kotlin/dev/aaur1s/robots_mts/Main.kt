package dev.aaur1s.robots_mts

import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.sendControlCommand
import dev.aaur1s.robots_mts.robot.startTelemetryListener

import kotlinx.coroutines.delay
import kotlinx.coroutines.runBlocking

import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.cos
import kotlin.math.sin
import kotlin.math.sqrt

suspend fun driveToPoint(targetX: Double, targetY: Double) {
    val maxForward = 0.4f
    val maxRotation = 0.4f
    val minForward = 0.08f
    val kP_angle = 2.0
    val dt = 0.05
    val positionTolerance = 0.02  // общий допуск по расстоянию
    val angleTolerance = 0.1      // допуск по углу

    fun normalizeAngle(angle: Double): Double =
        atan2(sin(angle), cos(angle))

    // --- Поворот на цель ---
    suspend fun rotateToAngle(targetAngle: Double) {
        val kP = 1.5
        while (true) {
            val robotTh = Robot.data.telemetry.odometryTh
            val angleError = normalizeAngle(targetAngle - robotTh)

            println("Rotate: Th=${"%.3f".format(robotTh)} Err=${"%.3f".format(angleError)}")

            if (abs(angleError) < angleTolerance) break

            val rotation = (kP * angleError).coerceIn(-maxRotation.toDouble(), maxRotation.toDouble())
            Robot.sendControlCommand(0f, rotation.toFloat())
            delay((dt * 1000).toLong())
        }
        Robot.sendControlCommand(0f, 0f)
    }

    // --- Движение прямо с подруливанием ---
    suspend fun driveStraightToPoint(targetX: Double, targetY: Double) {
        var lastX = Robot.data.telemetry.odometryX.toDouble()
        var lastY = Robot.data.telemetry.odometryY.toDouble()

        while (true) {
            val telemetry = Robot.data.telemetry
            // Убираем проверку на 0 - работаем с отрицательными координатами
            val robotX = telemetry.odometryX.toDouble()
            val robotY = telemetry.odometryY.toDouble()
            val robotTh = telemetry.odometryTh

            lastX = robotX
            lastY = robotY

            val dx = targetX - robotX
            val dy = targetY - robotY
            val distanceToTarget = sqrt(dx * dx + dy * dy)

            // Правильное условие остановки - по общему расстоянию
            if (distanceToTarget < positionTolerance) {
                println("Target reached! Distance: ${"%.3f".format(distanceToTarget)}")
                break
            }

            val desiredAngle = atan2(dy, dx)
            val angleError = normalizeAngle(desiredAngle - robotTh)

            // Динамическая скорость - уменьшаем при приближении к цели
            val forward = if (distanceToTarget > 0.5) {
                maxForward.toDouble()
            } else {
                (minForward + (maxForward - minForward) * (distanceToTarget / 0.5)).toDouble()
            }.coerceIn(minForward.toDouble(), maxForward.toDouble())

            val rotation = (kP_angle * angleError).coerceIn(-maxRotation.toDouble(), maxRotation.toDouble())

            println(
                "Drive: X=${"%.3f".format(robotX)} " +
                "Y=${"%.3f".format(robotY)} " +
                "Dist=${"%.3f".format(distanceToTarget)} " +
                "Th=${"%.3f".format(robotTh)} " +
                "Err=${"%.3f".format(angleError)}"
            )

            Robot.sendControlCommand(forward.toFloat(), rotation.toFloat())
            delay((dt * 1000).toLong())
        }

        Robot.sendControlCommand(0f, 0f)
    }

    // --- Основной процесс ---
    val telemetry = Robot.data.telemetry
    val dx = targetX - telemetry.odometryX
    val dy = targetY - telemetry.odometryY
    val targetAngle = atan2(dy, dx)

    rotateToAngle(targetAngle)
    driveStraightToPoint(targetX, targetY)
}

fun main(args: Array<String>) = runBlocking {
    Robot.startTelemetryListener()
    delay(500)
    
    // Правильная проверка инициализации телеметрии


    // Тестируем отрицательные координаты
    driveToPoint(0.2, -0.2)
    delay(1000)
    driveToPoint(-0.5, -0.3)  // Добавляем тест с отрицательными Y
}