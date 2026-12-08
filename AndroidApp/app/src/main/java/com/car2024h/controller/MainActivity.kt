package com.car2024h.controller

import android.Manifest
import android.annotation.SuppressLint
import android.bluetooth.BluetoothAdapter
import android.bluetooth.BluetoothDevice
import android.bluetooth.BluetoothManager
import android.bluetooth.BluetoothSocket
import android.content.pm.PackageManager
import android.graphics.Color
import android.os.Build
import android.os.Bundle
import android.view.Gravity
import android.view.ViewGroup.LayoutParams.MATCH_PARENT
import android.view.ViewGroup.LayoutParams.WRAP_CONTENT
import android.widget.*
import androidx.appcompat.app.AlertDialog
import androidx.appcompat.app.AppCompatActivity
import androidx.core.app.ActivityCompat
import java.io.BufferedReader
import java.io.InputStreamReader
import java.io.OutputStream
import java.util.UUID
import java.util.regex.Pattern

class MainActivity : AppCompatActivity() {

    private val sppUuid: UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB")

    private var btAdapter: BluetoothAdapter? = null
    private var btSocket: BluetoothSocket? = null
    private var btOut: OutputStream? = null
    @Volatile private var connected = false

    private lateinit var tvStatus: TextView
    private lateinit var tvTelemetry: TextView
    private lateinit var tvLog: TextView
    private lateinit var trackView: TrackView

    private var kpVal = 6.5f
    private var kdVal = 2.0f
    private var spdVal = 18.0f
    private var abVal = 150.0f
    private var bcVal = 150.0f
    private var angAddVal = 0.0f

    private lateinit var etKp: EditText
    private lateinit var etKd: EditText
    private lateinit var etSpd: EditText
    private lateinit var etAb: EditText
    private lateinit var etBc: EditText
    private lateinit var etAng: EditText

    private val telemetryPat = Pattern.compile("X=(-?\\d+\\.?\\d*)\\s+Y=(-?\\d+\\.?\\d*)\\s+Yaw=(-?\\d+\\.?\\d*)")
    private val autoTunePat = Pattern.compile("AutoTune\\s+Kp=(\\d+\\.?\\d*)\\s+Kd=(\\d+\\.?\\d*)")
    private val mapSizePat = Pattern.compile("MapSize\\s+AB=(\\d+\\.?\\d*)\\s+BC=(\\d+\\.?\\d*)")

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)

        val mgr = getSystemService(BLUETOOTH_SERVICE) as BluetoothManager
        btAdapter = mgr.adapter

        setContentView(buildUi())
        requestBtPermissions()
    }

    private fun buildUi(): ScrollView {
        val scroll = ScrollView(this)
        val root = LinearLayout(this).apply {
            orientation = LinearLayout.VERTICAL
            setPadding(24, 24, 24, 24)
        }
        scroll.addView(root)

        // 1. 顶部连接栏
        val topRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL; gravity = Gravity.CENTER_VERTICAL }
        val btnConn = Button(this).apply {
            text = "连接蓝牙 (HC-05/06)"
            setOnClickListener { showPairedDevicesDialog() }
        }
        tvStatus = TextView(this).apply {
            text = "  未连接"
            setTextColor(Color.RED)
            textSize = 15f
        }
        topRow.addView(btnConn)
        topRow.addView(tvStatus)
        root.addView(topRow)

        // 2. 实时坐标
        tvTelemetry = TextView(this).apply {
            text = "X: 0.0 cm   Y: 0.0 cm   Yaw: 0.0°"
            textSize = 16f
            setPadding(0, 12, 0, 12)
        }
        root.addView(tvTelemetry)

        // 3. 实时轨迹画布
        trackView = TrackView(this).apply {
            layoutParams = LinearLayout.LayoutParams(MATCH_PARENT, 680)
        }
        root.addView(trackView)

        // 4. 发车 / 急停 / 校准 / 清空
        val ctrlRow = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            setPadding(0, 16, 0, 8)
        }
        fun addActionBtn(label: String, bg: Int, cmd: () -> Unit) {
            val b = Button(this).apply {
                text = label
                setBackgroundColor(bg)
                setTextColor(Color.WHITE)
                layoutParams = LinearLayout.LayoutParams(0, WRAP_CONTENT, 1f).apply { setMargins(6, 0, 6, 0) }
                setOnClickListener { cmd() }
            }
            ctrlRow.addView(b)
        }
        addActionBtn("发车(G)", Color.parseColor("#2E7D32")) { sendCmd("G") }
        addActionBtn("急停(T)", Color.parseColor("#C62828")) { sendCmd("T") }
        addActionBtn("校准(C)", Color.parseColor("#1565C0")) { trackView.clearTrack(); sendCmd("C;") }
        addActionBtn("清屏", Color.parseColor("#455A64")) { trackView.clearTrack() }
        root.addView(ctrlRow)

        // 5. 模式切换
        val modeRow = LinearLayout(this).apply { orientation = LinearLayout.HORIZONTAL }
        for (m in 1..5) {
            val b = Button(this).apply {
                text = "M$m"
                layoutParams = LinearLayout.LayoutParams(0, WRAP_CONTENT, 1f).apply { setMargins(4, 0, 4, 0) }
                setOnClickListener { sendCmd("M$m;") }
            }
            modeRow.addView(b)
        }
        root.addView(modeRow)

        // 6. PID 与路径参数调节
        etKp = addTunerRow(root, "循迹 Kp", kpVal, 0.5f, "P") { kpVal = it }
        etKd = addTunerRow(root, "循迹 Kd", kdVal, 0.5f, "D") { kdVal = it }
        etSpd = addTunerRow(root, "速度 Spd", spdVal, 2.0f, "S") { spdVal = it }
        etAb = addTunerRow(root, "AB 距离", abVal, 5.0f, "A") { abVal = it }
        etBc = addTunerRow(root, "BC 距离", bcVal, 5.0f, "B") { bcVal = it }
        etAng = addTunerRow(root, "题3加角", angAddVal, 1.0f, "R") { angAddVal = it }

        // 7. 日志
        tvLog = TextView(this).apply {
            text = "日志:\n"
            textSize = 12f
            setPadding(0, 16, 0, 0)
        }
        root.addView(tvLog)

        return scroll
    }

    private fun addTunerRow(
        parent: LinearLayout, label: String, initVal: Float, step: Float, prefix: String, onUpdate: (Float) -> Unit
    ): EditText {
        val row = LinearLayout(this).apply {
            orientation = LinearLayout.HORIZONTAL
            gravity = Gravity.CENTER_VERTICAL
            setPadding(0, 6, 0, 6)
        }
        val tv = TextView(this).apply { text = "$label:"; layoutParams = LinearLayout.LayoutParams(190, WRAP_CONTENT) }
        val et = EditText(this).apply {
            setText(String.format("%.1f", initVal))
            gravity = Gravity.CENTER
            layoutParams = LinearLayout.LayoutParams(150, WRAP_CONTENT)
        }
        val btnMinus = Button(this).apply {
            text = "-"
            setOnClickListener {
                val v = (et.text.toString().toFloatOrNull() ?: initVal) - step
                et.setText(String.format("%.1f", v))
                onUpdate(v)
                sendCmd(String.format("%s%.2f;", prefix, v))
            }
        }
        val btnPlus = Button(this).apply {
            text = "+"
            setOnClickListener {
                val v = (et.text.toString().toFloatOrNull() ?: initVal) + step
                et.setText(String.format("%.1f", v))
                onUpdate(v)
                sendCmd(String.format("%s%.2f;", prefix, v))
            }
        }
        val btnSend = Button(this).apply {
            text = "发"
            setOnClickListener {
                val v = et.text.toString().toFloatOrNull() ?: initVal
                onUpdate(v)
                sendCmd(String.format("%s%.2f;", prefix, v))
            }
        }
        row.addView(tv); row.addView(btnMinus); row.addView(et); row.addView(btnPlus); row.addView(btnSend)
        parent.addView(row)
        return et
    }

    private fun requestBtPermissions() {
        val perms = if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(Manifest.permission.BLUETOOTH_CONNECT, Manifest.permission.BLUETOOTH_SCAN)
        } else {
            arrayOf(Manifest.permission.ACCESS_FINE_LOCATION)
        }
        ActivityCompat.requestPermissions(this, perms, 100)
    }

    @SuppressLint("MissingPermission")
    private fun showPairedDevicesDialog() {
        val adapter = btAdapter ?: return
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S &&
            ActivityCompat.checkSelfPermission(this, Manifest.permission.BLUETOOTH_CONNECT) != PackageManager.PERMISSION_GRANTED
        ) {
            requestBtPermissions()
            return
        }
        val devices = adapter.bondedDevices.toList()
        if (devices.isEmpty()) {
            Toast.makeText(this, "请先在手机系统蓝牙里配对 HC-05/HC-06 (密码1234)", Toast.LENGTH_LONG).show()
            return
        }
        val names = devices.map { "${it.name}\n${it.address}" }.toTypedArray()
        AlertDialog.Builder(this)
            .setTitle("选择已配对的小车蓝牙")
            .setItems(names) { _, which -> connectDevice(devices[which]) }
            .show()
    }

    @SuppressLint("MissingPermission")
    private fun connectDevice(device: BluetoothDevice) {
        tvStatus.text = "  连接中..."
        tvStatus.setTextColor(Color.parseColor("#EF6C00"))
        Thread {
            try {
                btSocket?.close()
                val sock = device.createRfcommSocketToServiceRecord(sppUuid)
                sock.connect()
                btSocket = sock
                btOut = sock.outputStream
                connected = true
                runOnUiThread {
                    tvStatus.text = "  已连接 ${device.name}"
                    tvStatus.setTextColor(Color.parseColor("#2E7D32"))
                }
                val reader = BufferedReader(InputStreamReader(sock.inputStream))
                while (connected) {
                    val line = reader.readLine() ?: break
                    runOnUiThread { handleLine(line.trim()) }
                }
            } catch (e: Exception) {
                connected = false
                runOnUiThread {
                    tvStatus.text = "  连接失败/断开"
                    tvStatus.setTextColor(Color.RED)
                    appendLog("错误: ${e.message}")
                }
            }
        }.start()
    }

    private fun handleLine(line: String) {
        appendLog("[Car] $line")
        val at = autoTunePat.matcher(line)
        if (at.find()) {
            etKp.setText(at.group(1))
            etKd.setText(at.group(2))
            return
        }
        val ms = mapSizePat.matcher(line)
        if (ms.find()) {
            etAb.setText(ms.group(1))
            etBc.setText(ms.group(2))
            return
        }
        val m = telemetryPat.matcher(line)
        if (m.find()) {
            val x = m.group(1)?.toFloatOrNull() ?: 0f
            val y = m.group(2)?.toFloatOrNull() ?: 0f
            val yaw = m.group(3)?.toFloatOrNull() ?: 0f
            tvTelemetry.text = String.format("X: %.1f cm   Y: %.1f cm   Yaw: %.1f°", x, y, yaw)
            trackView.addPoint(x, y, yaw)
        }
    }

    private fun sendCmd(cmd: String) {
        if (!connected || btOut == null) {
            Toast.makeText(this, "请先连接蓝牙", Toast.LENGTH_SHORT).show()
            return
        }
        Thread {
            try {
                btOut?.write(cmd.toByteArray())
                btOut?.flush()
                runOnUiThread { appendLog("[发送] $cmd") }
            } catch (e: Exception) {
                runOnUiThread { appendLog("发送失败: ${e.message}") }
            }
        }.start()
    }

    private fun appendLog(msg: String) {
        val lines = (tvLog.text.toString() + msg + "\n").lines().takeLast(8)
        tvLog.text = lines.joinToString("\n")
    }

    override fun onDestroy() {
        super.onDestroy()
        connected = false
        try { btSocket?.close() } catch (_: Exception) {}
    }
}
