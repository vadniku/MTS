package dev.aaur1s.robots_mts.robot

import io.ktor.utils.io.core.readBytes
import kotlinx.io.Buffer
import kotlinx.io.readFloatLe
import kotlinx.io.readIntLe

data class RobotData(
    val telemetry: TelemetryData,
    val lidar: LidarData,
) {
    data class TelemetryData(
        // одометрия X (м)
        val odometryX: Float,

        // одометрия Y (м)
        val odometryY: Float,

        // угол робота (рад)
        val odometryTh: Float,

        // скорость по X (м/с)
        val velocityX: Float,

        // скорость по Y (м/с)
        val velocityY: Float,

        // угловая скорость (рад/с)
        val velocityTh: Float,

        // угловая скорость по оси X (roll rate, рад/с)
        val angularVelocityX: Float,

        // угловая скорость по оси Y (pitch rate, рад/с)
        val angularVelocityY: Float,

        // угловая скорость по оси Z (yaw rate, рад/с)
        val angularVelocityZ: Float,
    )

    data class LidarData(
        // N значений float32 — массив дистанций лидара (м).
        val distances: List<Float>,
    ) {
        operator fun get(angle: Int): Float = distances[angle]
    }

    companion object {
        fun parse(buffer: Buffer): RobotData {
            // Может быть заголовок 4 байта — читаем осторожно
            val header = try { buffer.readBytes(4) } catch (_: Exception) { ByteArray(0) }

            val telemetry = TelemetryData(
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
                buffer.readFloatLe(),
            )

            val lidarCount = try { buffer.readIntLe() } catch (_: Exception) { 0 }
            val lidarList = mutableListOf<Float>()
            repeat(lidarCount) {
                lidarList += try { buffer.readFloatLe() } catch (_: Exception) { Float.NaN }
            }

            return RobotData(telemetry, LidarData(lidarList))
        }
    }
}