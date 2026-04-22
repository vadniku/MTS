package dev.aaur1s.robots_mts


import dev.aaur1s.robots_mts.control.DriveControl
import dev.aaur1s.robots_mts.math.Grid
import dev.aaur1s.robots_mts.robot.Robot
import dev.aaur1s.robots_mts.robot.startTelemetryListener
import dev.aaur1s.robots_mts.utils.ImageWrapper
import com.cyberbotics.webots.controller.Robot as WebotsRobot
import com.cyberbotics.webots.controller.Motor
import kotlinx.coroutines.delay



fun main() {
    val robot = WebotsRobot()
    val timeStep = 32

    val leftWheel = robot.getDevice("left wheel motor") as Motor
    val rightWheel = robot.getDevice("right wheel motor") as Motor

    // Убираем ограничение по позиции, чтобы моторы крутились бесконечно
    leftWheel.setPosition(Double.POSITIVE_INFINITY)
    rightWheel.setPosition(Double.POSITIVE_INFINITY)

    val drive = DriveControl(robot, leftWheel, rightWheel, timeStep)

    // Пример сценария движения
    drive.forward(3.0, 5.0)  // ехать вперёд 5 секунд
    drive.right(5.0, 2.0)    // повернуть направо 2 секунды
    drive.backward(2.0, 3.0) // назад 3 секунды
    drive.left(5.0, 2.0)     // повернуть влево 2 секунды
}