package dev.aaur1s.robots_mts.utils

import io.ktor.util.logging.*

private val logger = KtorSimpleLogger("Aaur1s")

fun logInfo(message: Any) = logger.info(message.toString())
fun logDebug(message: Any) = logger.debug(message.toString())
fun logWarn(message: Any) = logger.warn(message.toString())
fun logError(message: Any, throwable: Throwable? = null) = if (throwable == null) logger.error(message.toString()) else logger.error(message.toString(), throwable)