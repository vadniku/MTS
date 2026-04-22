package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.utils.logError
import io.ktor.network.selector.*
import io.ktor.network.sockets.*
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.async
import kotlinx.coroutines.isActive
import kotlinx.io.Buffer
import kotlinx.io.writeFloatLe

val selector = SelectorManager(Dispatchers.IO)

val telemetrySocket = aSocket(selector).udp()
val controlSocket = aSocket(selector).udp()

suspend fun Robot.startTelemetryListener() {
    val boundSocket = telemetrySocket.bind(InetSocketAddress(IP, TELEMETRY_PORT)) {
        reuseAddress = true
    }

    CoroutineScope(Dispatchers.IO).async {
        while (isActive) {
            try {
                val packet = boundSocket.receive()
                val buffer = packet.packet.buffer
                data = RobotData.parse(buffer)
                onDataChanged()
            } catch (e: Exception) {
                logError("Error receiving telemetry: ${e.message}")
            }
        }
    }.also { job ->
        job.invokeOnCompletion {
            runCatching { boundSocket.close() }
        }
    }
}

suspend fun Robot.sendControlCommand(velocityX: Number, angleZ: Number) {
    try {
        val connectedSocket = controlSocket.connect(
            InetSocketAddress(IP, CONTROL_PORT)
        ) { reuseAddress = true }

        val buffer = Buffer().apply {
            writeFloatLe(velocityX.toFloat())
            writeFloatLe(angleZ.toFloat())
        }

        connectedSocket.send(Datagram(buffer, connectedSocket.remoteAddress))
    } catch (e: Exception) {
        logError("Error sending control command: ${e.message}")
        throw e
    }
}