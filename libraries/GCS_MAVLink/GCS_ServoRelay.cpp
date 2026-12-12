#include "GCS.h"

#include "AP_ServoRelayEvents/AP_ServoRelayEvents.h"

#if AP_MAVLINK_SERVO_RELAY_ENABLED

MAV_RESULT GCS_MAVLINK::handle_servorelay_message(const mavlink_command_int_t &packet)
{
    AP_ServoRelayEvents *handler = AP::servorelayevents();
    if (handler == nullptr) {
        return MAV_RESULT_UNSUPPORTED;
    }

    MAV_RESULT result = MAV_RESULT_FAILED;

    switch (packet.command) {
    case MAV_CMD_DO_SET_SERVO:
        if (handler->do_set_servo(packet.param1, packet.param2)) {
            result = MAV_RESULT_ACCEPTED;
        }
        break;

    case MAV_CMD_DO_REPEAT_SERVO:
        if (handler->do_repeat_servo(packet.param1, packet.param2, packet.param3, packet.param4 * 1000)) {
            result = MAV_RESULT_ACCEPTED;
        }
        break;

#if AP_RELAY_ENABLED
    case MAV_CMD_DO_SET_RELAY:
#if AP_RELAY_DUTY_CYCLE_ENABLED
        // Sedna: param2=3 duty cycles the relay, param3 seconds on, param4
        // seconds off (MAVLink allows other "setting" values per system).
        // 0 off, 1 on, anything else toggles, as upstream (2 is the usual
        // toggle). Firmware without duty cycling also toggles on 3, so only
        // send it to an autopilot that reports RELAY_MODE_STATUS.
        if (is_equal(packet.param2, 3.0f)) {
            if (handler->do_set_relay_duty_cycle(packet.param1, packet.param3, packet.param4)) {
                result = MAV_RESULT_ACCEPTED;
            } else {
                result = MAV_RESULT_DENIED;
            }
            break;
        }
#endif
        if (handler->do_set_relay(packet.param1, packet.param2)) {
            result = MAV_RESULT_ACCEPTED;
        }
        break;

    case MAV_CMD_DO_REPEAT_RELAY:
        if (handler->do_repeat_relay(packet.param1, packet.param2, packet.param3 * 1000)) {
            result = MAV_RESULT_ACCEPTED;
        }
        break;
#endif

    default:
        result = MAV_RESULT_UNSUPPORTED;
        break;
    }

    return result;
}

#endif  // AP_MAVLINK_SERVO_RELAY_ENABLED
