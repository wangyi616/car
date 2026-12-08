package com.car2024h.controller

import android.content.Context
import android.graphics.*
import android.util.AttributeSet
import android.view.View
import kotlin.math.*

class TrackView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    private val points = mutableListOf<Pair<Float, Float>>()
    private var lastYawDeg = 0f

    private val bgPaint = Paint().apply { color = Color.parseColor("#11161D") }
    private val gridPaint = Paint().apply {
        color = Color.parseColor("#1B2430")
        strokeWidth = 2f
    }
    private val axisPaint = Paint().apply {
        color = Color.parseColor("#2E3D4F")
        strokeWidth = 2f
        pathEffect = DashPathEffect(floatArrayOf(10f, 10f), 0f)
    }
    private val trackPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#4FC3F7")
        strokeWidth = 5f
        style = Paint.Style.STROKE
        strokeJoin = Paint.Join.ROUND
        strokeCap = Paint.Cap.ROUND
    }
    private val originPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.parseColor("#FFD54F") }
    private val carPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply { color = Color.parseColor("#FF5252") }
    private val arrowPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#FFEB3B")
        strokeWidth = 5f
        strokeCap = Paint.Cap.ROUND
    }
    private val textPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#80DEEA")
        textSize = 30f
        typeface = Typeface.MONOSPACE
    }

    fun addPoint(x: Float, y: Float, yawDeg: Float) {
        points.add(x to y)
        if (points.size > 2500) points.removeAt(0)
        lastYawDeg = yawDeg
        invalidate()
    }

    fun clearTrack() {
        points.clear()
        invalidate()
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val w = width.toFloat().coerceAtLeast(200f)
        val h = height.toFloat().coerceAtLeast(200f)
        canvas.drawRect(0f, 0f, w, h, bgPaint)

        var minX = 0f
        var maxX = 0f
        var minY = 0f
        var maxY = 0f
        if (points.isNotEmpty()) {
            minX = min(0f, points.minOf { it.first })
            maxX = max(0f, points.maxOf { it.first })
            minY = min(0f, points.minOf { it.second })
            maxY = max(0f, points.maxOf { it.second })
        }

        val span = max(max(maxX - minX, maxY - minY), 80f) * 1.25f
        val cxWorld = (minX + maxX) / 2f
        val cyWorld = (minY + maxY) / 2f
        val scale = min(w, h) / span

        fun toPx(wx: Float, wy: Float): Pair<Float, Float> {
            return (w / 2f + (wx - cxWorld) * scale) to (h / 2f - (wy - cyWorld) * scale)
        }

        // 50cm 网格
        val step = 50f
        var gx = floor((cxWorld - (w / 2f) / scale) / step) * step
        val gxEnd = cxWorld + (w / 2f) / scale
        while (gx <= gxEnd) {
            val (px, _) = toPx(gx, 0f)
            canvas.drawLine(px, 0f, px, h, gridPaint)
            gx += step
        }
        var gy = floor((cyWorld - (h / 2f) / scale) / step) * step
        val gyEnd = cyWorld + (h / 2f) / scale
        while (gy <= gyEnd) {
            val (_, py) = toPx(0f, gy)
            canvas.drawLine(0f, py, w, py, gridPaint)
            gy += step
        }

        // 原点十字线
        val (ox, oy) = toPx(0f, 0f)
        canvas.drawLine(0f, oy, w, oy, axisPaint)
        canvas.drawLine(ox, 0f, ox, h, axisPaint)
        canvas.drawCircle(ox, oy, 9f, originPaint)

        // 轨迹线
        if (points.size >= 2) {
            val path = Path()
            val (sx, sy) = toPx(points[0].first, points[0].second)
            path.moveTo(sx, sy)
            for (i in 1 until points.size) {
                val (px, py) = toPx(points[i].first, points[i].second)
                path.lineTo(px, py)
            }
            canvas.drawPath(path, trackPaint)
        }

        // 当前位置与朝向箭头
        if (points.isNotEmpty()) {
            val (lx, ly) = toPx(points.last().first, points.last().second)
            val rad = Math.toRadians(lastYawDeg.toDouble())
            val ax = lx + (30.0 * cos(rad)).toFloat()
            val ay = ly - (30.0 * sin(rad)).toFloat()
            canvas.drawLine(lx, ly, ax, ay, arrowPaint)
            canvas.drawCircle(lx, ly, 10f, carPaint)

            val dx = points.maxOf { it.first } - points.minOf { it.first }
            val dy = points.maxOf { it.second } - points.minOf { it.second }
            canvas.drawText(
                String.format("50cm/格  X跨:%.1f  Y跨:%.1f", dx, dy),
                20f, 42f, textPaint
            )
        } else {
            canvas.drawText("50cm/格  等待蓝牙数据...", 20f, 42f, textPaint)
        }
    }
}
