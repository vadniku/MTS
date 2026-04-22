package dev.aaur1s.robots_mts.robot

import dev.aaur1s.robots_mts.math.Grid
import io.ktor.network.selector.SelectorManager
import io.ktor.network.sockets.Datagram
import io.ktor.network.sockets.InetSocketAddress
import io.ktor.network.sockets.aSocket
import kotlinx.coroutines.CoroutineScope
import kotlinx.coroutines.Dispatchers
import kotlinx.coroutines.async
import kotlinx.coroutines.isActive
import kotlinx.io.Buffer
import kotlinx.io.writeFloatLe

suspend fun Robot.startTelemetryListener() {
    val selector = SelectorManager(Dispatchers.IO)
    val socket = aSocket(selector).udp().bind(IP, TELEMETRY_PORT) { reuseAddress = true }

    CoroutineScope(Dispatchers.IO).async {
        while (isActive) {
            val packet = socket.receive()
            val buffer = packet.packet.buffer
            data = RobotData.parse(buffer)
            onDataChanged()
        }
    }.start()
}

suspend fun Robot.sendControlCommand(velocityX: Float, angleZ: Float) {
    val selector = SelectorManager(Dispatchers.IO)
    val socket = aSocket(selector).udp().connect(InetSocketAddress(IP, CONTROL_PORT)) { reuseAddress = true }
    val buffer = Buffer()

    buffer.writeFloatLe(velocityX)
    buffer.writeFloatLe(angleZ)

    socket.send(Datagram(buffer, socket.remoteAddress))
}