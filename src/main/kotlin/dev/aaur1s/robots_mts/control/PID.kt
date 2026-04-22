package dev.aaur1s.robots_mts.control

class PID(
    private val kP: Double,
    private val kI: Double,
    private val kD: Double
) {
    private var integral = 0.0
    private var prevError = 0.0

    fun compute(setpoint: Double, input: Double, dt: Double): Double {
        val error = setpoint - input
        integral += error * dt
        val derivative = (error - prevError) / dt
        prevError = error
        return error * kP + integral * kI + derivative * kD
    }
}
