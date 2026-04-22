package dev.aaur1s.robots_mts.math.geometry

import java.util.Collections

class SparseMatrix<T : Any>(
    val defaultValue: T,
) {
    private val storage = Collections.synchronizedMap(mutableMapOf<Pair<Int, Int>, T>())

    val entries get() = synchronized(storage) { storage.entries.toSet() }

    operator fun get(key: Pair<Int, Int>): T? = storage[key]

    operator fun get(x: Int, y: Int): T? = this[x to y]

    operator fun set(key: Pair<Int, Int>, t: T) { storage[key] = t }

    operator fun set(x: Int, y: Int, t: T) { this[x to y] = t }

    operator fun contains(key: Pair<Int, Int>) = storage.containsKey(key)

    operator fun contains(value: T) = storage.containsValue(value)

    fun remove(key: Pair<Int, Int>) { storage.remove(key) }

    fun getOrDefault(key: Pair<Int, Int>): T = this[key] ?: defaultValue

    fun getOrDefault(x: Int, y: Int): T = this[x, y] ?: defaultValue

    fun clear() = storage.clear()
}
