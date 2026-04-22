package control

class PIDController(
    private val Kp: Double,
    private val Ki: Double,
    private val Kd: Double
) {
    private var integral = 0.0
    private var prevError = 0.0

    fun compute(setpoint: Double, input: Double, dt: Double): Double {
        val error = setpoint - input
        integral += error * dt
        val derivative = (error - prevError) / dt
        prevError = error
        return error * Kp + integral * Ki + derivative * Kd
    }
}
