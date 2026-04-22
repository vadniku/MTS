package dev.aaur1s.robots_mts.utils

import dev.aaur1s.robots_mts.math.geometry.Angle
import dev.aaur1s.robots_mts.math.geometry.Angle.Companion.radians
import kotlin.math.PI
import kotlin.math.sqrt

fun normalizeToPI(angle: Angle): Angle {
    var ang = angle
    while (ang >= PI.radians) ang -= (2 * PI).radians
    while (ang <= -PI.radians) ang += (2 * PI).radians
    return ang
}

fun <T: Number> distanceBetweenPoints(point1: Pair<T, T>, point2: Pair<T, T>): Float {
    val dx = point1.first.toDouble() - point2.first.toDouble()
    val dy = point1.second.toDouble() - point2.second.toDouble()
    return sqrt(dx*dx + dy*dy).toFloat()
}