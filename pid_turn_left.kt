
import kotlin.math.abs
import kotlin.random.Random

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
        val derivative = (error - prevError) / dt
        integral += error * dt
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

    var gyroAngle = 0.0            // текущий угол (обновляется через фильтр)
    val targetAngle = -100.0       // целевой угол поворота
    val dt = 0.1                    // шаг времени (например, 100 мс)

    // Переменные для моторов
    var leftMotor = 0.0
    var rightMotor = 0.0
    val motorBaseSpeed = 50.0       // базовая скорость вращения


    while (abs(gyroAngle - targetAngle) > 0.5) {
        // --- ЗДЕСЬ ЧИТАЕМ ДАННЫЕ С СЕНСОРОВ ---
        val gyroRate: Double = readGyroRate()    // скорость вращения с гироскопа
        val accAngle: Double = readAccAngle()    // угол с акселерометра

        // --- Обновляем угол через комплементарный фильтр ---
        gyroAngle = filter.filter(gyroRate, accAngle, dt, gyroAngle)

        // --- PID корректировка ---
        val correction = pid.compute(targetAngle, gyroAngle, dt)

        // --- Управление моторами для поворота на месте ---
        leftMotor = (-correction).coerceIn(-100.0, 100.0)
        rightMotor = (correction).coerceIn(-100.0, 100.0)

        // --- ОТПРАВКА КОМАНД НА МОТОРЫ ---
        setMotorSpeeds(leftMotor, rightMotor)
    }
}


fun readGyroRate(): Double {
    // Вернуть реальную скорость вращения с гироскопа
    return 0.0
}

fun readAccAngle(): Double {
    // Вернуть реальный угол с акселерометра
    return 0.0
}

fun setMotorSpeeds(left: Double, right: Double) {
    // Отправить команды на моторы
}