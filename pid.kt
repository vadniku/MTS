// --- PID контроллер ---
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

// --- Комплементарный фильтр ---
class ComplementaryFilter(private val alpha: Double = 0.98) {
    fun filter(gyroRate: Double, accAngle: Double, dt: Double, prevAngle: Double): Double {
        return alpha * (prevAngle + gyroRate * dt) + (1 - alpha) * accAngle
    }
}

fun main() {
    val pid = PIDController(Kp = 3.0, Ki = 0.1, Kd = 1.0)
    val filter = ComplementaryFilter(alpha = 0.98)

    var gyroAngle = 0.0           // текущий угол
    val targetAngle = 90.0        // целевой угол
    val dt = 0.1                   // шаг обновления (сек)

    var leftMotor = 0.0           // переменная для левого мотора
    var rightMotor = 0.0          // переменнаяы для правого мотора
    val motorBaseSpeed = 100.0    // базовая скорость моторов

    // --- Чтение данных с сенсоров ---
    val gyroRate: Double = readGyroRate()    // скорость вращения с гироскопа
    val accAngle: Double = readAccAngle()    // угол с акселерометра

    // --- Обновление угла через фильтр ---
    gyroAngle = filter.filter(gyroRate, accAngle, dt, gyroAngle)

    // --- Вычисление корректировки PID ---
    val correction = pid.compute(targetAngle, gyroAngle, dt)

    // --- Управление моторами ---
    leftMotor = (motorBaseSpeed - correction).coerceIn(0.0, 100.0)
    rightMotor = (motorBaseSpeed + correction).coerceIn(0.0, 100.0)

    // --- отправить значения на моторы ---
    setMotorSpeeds(leftMotor, rightMotor)
}

fun readGyroRate(): Double {
    // Вернуть скорость вращения с гироскопа
    return 0.0
}

fun readAccAngle(): Double {
    // Вернуть угол с акселерометра
    return 0.0
}

fun setMotorSpeeds(left: Double, right: Double) {
    // Отправить команды на моторы
}
