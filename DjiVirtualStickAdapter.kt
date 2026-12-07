package com.mrrdrones.remote.prototype

import android.util.Log
import dji.sdk.keyvalue.value.flightcontroller.FlightControlAuthority
import dji.sdk.keyvalue.value.flightcontroller.FlightControlAuthorityChangeReason
import dji.sdk.keyvalue.value.flightcontroller.FlightCoordinateSystem
import dji.sdk.keyvalue.value.flightcontroller.RollPitchControlMode
import dji.sdk.keyvalue.value.flightcontroller.VerticalControlMode
import dji.sdk.keyvalue.value.flightcontroller.VirtualStickFlightControlParam
import dji.sdk.keyvalue.value.flightcontroller.YawControlMode
import dji.v5.common.callback.CommonCallbacks
import dji.v5.common.error.IDJIError
import dji.v5.manager.aircraft.virtualstick.VirtualStickManager
import dji.v5.manager.aircraft.virtualstick.VirtualStickState
import dji.v5.manager.aircraft.virtualstick.VirtualStickStateListener

/**
 * Supervised yaw-only demonstration; not a general-purpose flight controller.
 * No takeoff, landing, roll/pitch movement or vertical movement is exposed.
 * Real aircraft effects require MSDK authority and adequate local supervision.
 */
object DjiVirtualStickAdapter {
    private const val TAG = "MRR-VS"
    private const val YAW_RATE_DEG_S = 6.0 // engineering demo limit, NOT an approved flight limit

    private val lock = Any()
    private val manager get() = VirtualStickManager.getInstance()

    @Volatile private var requested = false
    @Volatile private var ready = false
    @Volatile var state: String = "DISABLED"
        private set

    fun isReady(): Boolean = ready && requested

    private val listener = object : VirtualStickStateListener {
        override fun onVirtualStickStateUpdate(stickState: VirtualStickState) {
            val enabled = stickState.isVirtualStickEnable
            val advanced = stickState.isVirtualStickAdvancedModeEnabled
            val authority = stickState.currentFlightControlAuthorityOwner
            val shouldRevoke: Boolean

            synchronized(lock) {
                val wasReady = ready
                ready = requested && enabled && advanced &&
                    authority == FlightControlAuthority.MSDK
                if (requested) {
                    state = if (ready) "READY" else
                        "WAITING: enabled=$enabled advanced=$advanced authority=$authority"
                } else if (!enabled) {
                    state = "DISABLED"
                }
                shouldRevoke = requested && wasReady && !ready
            }
            Log.i(TAG, "Virtual Stick: enabled=$enabled advanced=$advanced authority=$authority ready=$ready")
            if (shouldRevoke) {
                ControlCoordinator.revoke("DJI Virtual Stick authority changed")
            }
        }

        override fun onChangeReasonUpdate(reason: FlightControlAuthorityChangeReason) {
            Log.w(TAG, "DJI authority-change reason: $reason")
        }
    }

    fun start() {
        if (!TelemetryState.aircraftReady() || !TelemetryState.airborne()) {
            Log.e(TAG, "Refusing Virtual Stick: aircraft/airborne status not verified")
            ControlCoordinator.revoke("Aircraft not verified airborne")
            return
        }
        synchronized(lock) {
            if (requested) return
            requested = true
            ready = false
            state = "ENABLING"
        }
        Log.w(TAG, "Requesting DJI Virtual Stick for supervised YAW-ONLY demonstration")
        try {
            manager.setVirtualStickStateListener(listener)
            manager.enableVirtualStick(object : CommonCallbacks.CompletionCallback {
                override fun onSuccess() {
                    if (!requested) {
                        stop()
                        return
                    }
                    Log.i(TAG, "DJI Virtual Stick enable callback succeeded; requesting advanced mode")
                    manager.setVirtualStickAdvancedModeEnabled(true)
                    // READY is set only by state listener after enabled, advanced, and MSDK authority.
                }
                override fun onFailure(error: IDJIError) {
                    Log.e(TAG, "DJI Virtual Stick enable failed: $error")
                    ControlCoordinator.revoke("DJI Virtual Stick enable failed")
                }
            })
        } catch (e: Exception) {
            Log.e(TAG, "DJI Virtual Stick start exception", e)
            ControlCoordinator.revoke("DJI Virtual Stick start exception")
        }
    }

    private fun parameter(yawDegPerSec: Double) = VirtualStickFlightControlParam().apply {
        rollPitchControlMode = RollPitchControlMode.VELOCITY
        rollPitchCoordinateSystem = FlightCoordinateSystem.BODY
        yawControlMode = YawControlMode.ANGULAR_VELOCITY
        verticalControlMode = VerticalControlMode.VELOCITY
        pitch = 0.0
        roll = 0.0
        verticalThrottle = 0.0
        yaw = yawDegPerSec
    }

    fun sendYaw(normalizedYaw: Double) {
        if (!isReady()) return
        try {
            manager.sendVirtualStickAdvancedParam(
                parameter(normalizedYaw.coerceIn(-1.0, 1.0) * YAW_RATE_DEG_S)
            )
        } catch (e: Exception) {
            Log.e(TAG, "Failed to send yaw control", e)
            ControlCoordinator.revoke("DJI send error")
        }
    }

    fun stop() {
        val shouldDisable: Boolean
        synchronized(lock) {
            shouldDisable = requested || state != "DISABLED"
            requested = false
            ready = false
            if (shouldDisable) state = "DISABLING"
        }
        if (!shouldDisable) return
        try {
            // One neutral command, followed by authority release. Not a certified airborne failsafe.
            manager.sendVirtualStickAdvancedParam(parameter(0.0))
        } catch (e: Exception) {
            Log.w(TAG, "Could not send neutral Virtual Stick command: ${e.message}")
        }
        try {
            manager.disableVirtualStick(object : CommonCallbacks.CompletionCallback {
                override fun onSuccess() {
                    state = "DISABLED"
                    Log.i(TAG, "DJI Virtual Stick disabled")
                }
                override fun onFailure(error: IDJIError) {
                    state = "DISABLE_FAILED: $error"
                    Log.e(TAG, "DJI Virtual Stick disable failed: $error")
                }
            })
        } catch (e: Exception) {
            state = "DISABLE_EXCEPTION"
            Log.e(TAG, "DJI Virtual Stick disable exception", e)
        }
    }
}
