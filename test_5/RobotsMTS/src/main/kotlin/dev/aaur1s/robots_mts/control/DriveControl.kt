package dev.aaur1s.robots_mts.control

import com.cyberbotics.webots.controller.Robot
import com.cyberbotics.webots.controller.Motor

class DriveControl(
    private val robot: Robot,
    private val leftWheel: Motor,
    private val rightWheel: Motor,
    private val timeStep: Int
) {
    fun forward(speed: Double, seconds: Double) {
        move(seconds) {
            leftWheel.setVelocity(speed)
            rightWheel.setVelocity(speed)
        }
    }

    fun backward(speed: Double, seconds: Double) {
        move(seconds) {
            leftWheel.setVelocity(-speed)
            rightWheel.setVelocity(-speed)
        }
    }

    fun right(speed: Double, seconds: Double) {
        move(seconds) {
            leftWheel.setVelocity(speed)
            rightWheel.setVelocity(-speed)
        }
    }

    fun left(speed: Double, seconds: Double) {
        move(seconds) {
            leftWheel.setVelocity(-speed)
            rightWheel.setVelocity(speed)
        }
    }

    private fun move(seconds: Double, action: () -> Unit) {
        val startTime = robot.time
        while (robot.step(timeStep) != -1 && robot.time < startTime + seconds) {
            action()
        }
        stop()
    }

    private fun stop() {
        leftWheel.setVelocity(0.0)
        rightWheel.setVelocity(0.0)
    }
}
