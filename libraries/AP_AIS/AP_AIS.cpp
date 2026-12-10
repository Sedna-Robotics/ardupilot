/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

// Automatic Identification System, https://gpsd.gitlab.io/gpsd/AIVDM.html

// ToDo: enable receiving of the Mavlink AIS message, type bitmask?

#include "AP_AIS.h"

#if AP_AIS_ENABLED

#include <AP_Vehicle/AP_Vehicle_Type.h>

#define AP_AIS_DUMMY_METHODS_ENABLED ((AP_AIS_ENABLED == 2) && !APM_BUILD_TYPE(APM_BUILD_Rover))

#if !AP_AIS_DUMMY_METHODS_ENABLED

#include <AP_Logger/AP_Logger.h>
#include <AP_SerialManager/AP_SerialManager.h>
#include <GCS_MAVLink/GCS_MAVLink.h>
#include <GCS_MAVLink/GCS.h>
#include <AP_AHRS/AP_AHRS.h>
#include <AP_Common/ExpandingString.h>
#include <AC_Avoidance/AP_OADatabase.h>
#include <AP_RTC/AP_RTC.h>

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AP_AIS::var_info[] = {

    // @Param: TYPE
    // @DisplayName: AIS receiver type
    // @Description: AIS receiver type
    // @Values: 0:None,1:NMEA AIVDM message,2:em-trak (SRT) transceiver: NMEA plus heading out and health polling
    // @User: Standard
    // @RebootRequired: True
    AP_GROUPINFO_FLAGS("TYPE", 1, AP_AIS, _type, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: LIST_MAX
    // @DisplayName: AIS vessel list size
    // @Description: AIS list size of nearest vessels. Longer lists take longer to refresh with lower SRx_ADSB values.
    // @Range: 1 100
    // @User: Advanced
    AP_GROUPINFO("LIST_MAX", 2, AP_AIS, _max_list, 25),

    // @Param: TIME_OUT
    // @DisplayName: AIS vessel time out
    // @Description: if no updates are received in this time a vessel will be removed from the list
    // @Units: s
    // @Range: 1 2000
    // @User: Advanced
    AP_GROUPINFO("TIME_OUT", 3, AP_AIS, _time_out, 600),

    // @Param: LOGGING
    // @DisplayName: AIS logging options
    // @Description: Bitmask of AIS logging options
    // @Bitmask: 0:Log all AIVDM messages,1:Log only unsupported AIVDM messages,2:Log decoded messages
    // @User: Advanced
    AP_GROUPINFO("LOGGING", 4, AP_AIS, _log_options, AIS_OPTIONS_LOG_UNSUPPORTED_RAW | AIS_OPTIONS_LOG_DECODED),

    AP_GROUPEND
};

// constructor
AP_AIS::AP_AIS()
{
    if (_singleton != nullptr) {
        AP_HAL::panic("AIS must be singleton");
    }
    _singleton = this;

    AP_Param::setup_object_defaults(this, var_info);
}

// return true if AIS is enabled
bool AP_AIS::enabled() const
{ 
    return AISType(_type.get()) != AISType::NONE;
}

// Initialize the AIS object and prepare it for use
void AP_AIS::init()
{
    if (!enabled()) {
        return;
    }

    _uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_AIS, 0);
    if (_uart == nullptr) {
        return;
    }

    // AIS bursts at 38400 between 5 Hz updates; keep a larger receive buffer
    _uart->begin(AP::serialmanager().find_baudrate(AP_SerialManager::SerialProtocol_AIS, 0), 1024, 256);

    if (AISType(_type.get()) == AISType::SRT) {
        _srt.init(_uart);
    }
}

// update AIS, expected to be called at 20hz
void AP_AIS::update()
{
    if (!_uart || !enabled()) {
        return;
    }

    // read any available lines
    uint32_t nbytes = MIN(_uart->available(),1024U);
    while (nbytes-- > 0) {
        const int16_t byte = _uart->read();
        if (byte == -1) {
            break;
        }
        const char c = byte;

        // whole lines that are not AIS sentences go to the em-trak handler
        if (AISType(_type.get()) == AISType::SRT) {
            if (c == '\r' || c == '\n') {
                if (_line_len > 0 && !_line_overflow && _line[0] != '!') {
                    _line[_line_len] = 0;
                    _srt.handle_line(_line, AP_HAL::millis());
                }
                _line_len = 0;
                _line_overflow = false;
            } else if (_line_len < sizeof(_line) - 1) {
                _line[_line_len++] = c;
            } else {
                _line_overflow = true;
            }
        }

        if (decode(c)) {
            const bool log_all = (_log_options & AIS_OPTIONS_LOG_ALL_RAW) != 0;
            const bool log_unsupported = ((_log_options & AIS_OPTIONS_LOG_UNSUPPORTED_RAW) != 0) && !log_all; // only log unsupported if not logging all

            if (_incoming.total  > AIVDM_BUFFER_SIZE)  {
                // no point in trying to decode it wont fit
#if HAL_LOGGING_ENABLED
                if (log_all || log_unsupported) {
                    log_raw(&_incoming);
                }
#endif
                break;
            }
#if HAL_LOGGING_ENABLED
            if (log_all) {
                log_raw(&_incoming);
            }
#endif

            _decoding_own = _incoming.own;
            if (_incoming.num == 1 && _incoming.total == 1) {
                // single part message
                if (!payload_decode(_incoming.payload) && log_unsupported) {
#if HAL_LOGGING_ENABLED
                    // could not decode so log
                    log_raw(&_incoming);
#endif
                }
            } else if (_incoming.num == _incoming.total) {
                // last part of a multi part message
                uint8_t index = 0;

                // We have the last part, need to find preceding fragments
                const uint8_t parts = _incoming.num - 1;

                uint8_t msg_parts[parts];
                for  (uint8_t i = 0; i < AIVDM_BUFFER_SIZE; i++) {
                    // look for the rest of the message from the start of the buffer
                    // we assume the message has be received in the correct order
                    if (_AIVDM_buffer[i].num == (index + 1) && _AIVDM_buffer[i].total == _incoming.total && _AIVDM_buffer[i].ID == _incoming.ID) {
                        msg_parts[index] = i;
                        index++;
                        if (index >= parts) {
                            break;
                        }
                    }
                }

                // did we find the right number?
                if (parts != index) {
                    // could not find all of the message, save messages
#if HAL_LOGGING_ENABLED
                    if (log_unsupported) {
                        for (uint8_t i = 0; i < index; i++) {
                            log_raw(&_AIVDM_buffer[msg_parts[i]]);
                        }
                        log_raw(&_incoming);
                    }
#endif
                    // remove
                    for (uint8_t i = 0; i < index; i++) {
                        buffer_shift(msg_parts[i]);
                    }
                    break;
                }

                // combine packets
                ExpandingString s;
                s.append(_AIVDM_buffer[msg_parts[0]].payload, strlen(_AIVDM_buffer[msg_parts[0]].payload));
                for (uint8_t i = 1; i < index; i++) {
                    s.append(_AIVDM_buffer[msg_parts[i]].payload, strlen(_AIVDM_buffer[msg_parts[i]].payload));
                }
                s.append(_incoming.payload, strlen(_incoming.payload));
#if HAL_LOGGING_ENABLED
                const bool decoded = payload_decode(s.get_string());
#endif
                for (uint8_t i = 0; i < index; i++) {
#if HAL_LOGGING_ENABLED
                    // unsupported type, log and discard
                    if (!decoded && log_unsupported) {
                        log_raw(&_AIVDM_buffer[msg_parts[i]]);
                    }
#endif
                    buffer_shift(msg_parts[i]);
                }
#if HAL_LOGGING_ENABLED
                if (!decoded && log_unsupported) {
                    log_raw(&_incoming);
                }
#endif
            } else {
                // multi part message, store in buffer
                bool fits_in = false;
                for  (uint8_t i = 0; i < AIVDM_BUFFER_SIZE; i++) {
                    // find the first free spot
                    if (_AIVDM_buffer[i].num == 0 && _AIVDM_buffer[i].total == 0 && _AIVDM_buffer[i].ID == 0) {
                        _AIVDM_buffer[i] = _incoming;
                        fits_in = true;
                        break;
                    }
                }
                if (!fits_in) {
                    // remove the oldest message
#if HAL_LOGGING_ENABLED
                    if (log_unsupported) {
                        // log the unused message before removing it
                        log_raw(&_AIVDM_buffer[0]);
                    }
#endif
                    buffer_shift(0);
                    _AIVDM_buffer[AIVDM_BUFFER_SIZE - 1] = _incoming;
                }
            }
        }
    }

    const uint32_t now =  AP_HAL::millis();
    if (AISType(_type.get()) == AISType::SRT) {
        _srt.update(now);
    }
    evaluate_cpa(now);

    // remove expired items from the list
    const uint32_t timeout = _time_out * 1000;
    if (now < timeout) {
        return;
    }
    const uint32_t deadline = now - timeout;
    for (uint16_t i = 0; i < _list.max_items(); i++) {
        if (_list[i].last_update_ms < deadline && _list[i].last_update_ms != 0) {
            clear_list_item(i);
        }
    }
}

// Send a AIS mavlink message
void AP_AIS::send(mavlink_channel_t chan)
{
    if (!enabled()) {
        return;
    }

    if (AISType(_type.get()) == AISType::SRT) {
        _srt.send(chan);
    }
    send_cpa(chan);

    const uint16_t list_size = _list.max_items();
    const uint32_t now =  AP_HAL::millis();
    uint16_t search_length = 0;
    while (search_length < list_size) {
        _send_index++;
        search_length++;
        if (_send_index == list_size) {
            _send_index = 0;
        }
        if (_list[_send_index].last_update_ms != 0 &&
            (_list[_send_index].last_send_ms < _list[_send_index].last_update_ms || now -_list[_send_index].last_send_ms > 30000)) {
                // only re-send if there has been a change or the resend time has expired
                _list[_send_index].last_send_ms = now;
                _list[_send_index].info.tslc = (now - _list[_send_index].last_update_ms) * 0.001;
                mavlink_msg_ais_vessel_send_struct(chan,&_list[_send_index].info);
                return;
        }
    }
}

#if AP_OADATABASE_ENABLED
// Send a AIS vessel to the object avoidance database if its position is valid
void AP_AIS::send_to_object_avoidance_database(const struct ais_vehicle_t &vessel)
{
    // our own transceiver's report is not an obstacle
    if (_own_mmsi != 0 && vessel.info.MMSI == _own_mmsi) {
        return;
    }

    // No point if database is not enabled
    AP_OADatabase *oaDb = AP::oadatabase();
    if (oaDb == nullptr || !oaDb->healthy()) {
        return;
    }

    // Need a location to avoid
    if (!check_location(vessel.info.lat, vessel.info.lon)) {
        return;
    }

    // Populate location object
    const Location loc { vessel.info.lat, vessel.info.lon, 0, Location::AltFrame::ABOVE_ORIGIN };

    // Get position relative to origin
    Vector3f pos;
    if (!loc.get_vector_from_origin_NEU_m(pos)) {
        return;
    }

    // Need current position to calculate distance
    Vector2f current_pos;
    if (!AP::ahrs().get_relative_position_NE_origin_float(current_pos)) {
        return;
    }
    float distance = (pos.xy() - current_pos).length();

    if ((vessel.info.flags & AIS_FLAGS_VALID_DIMENSIONS) == 0) {
        // No dimensions, let the database calculate from the configured beam width
        oaDb->queue_push(pos, vessel.last_update_ms, distance, AP_OADatabase::OA_DbItem::Source::AIS, vessel.info.MMSI);
        return;
    }

    // Strictly even if we do have a valid dimension the "LARGE_DIMENSION" flags could be set meaning
    // the value is larger than what can be sent over AIS. Depending on where the receiver is mounted
    // on the vessel this may happen on vessels longer than 511m or wider than 63m it will always happen
    // on vessels longer than 1022m or wider than 126m
    // There is currently no real vessel that would cause this.

    if ((vessel.info.heading == 0) || (vessel.info.heading > 360 * 100)) {
        // Heading invalid, use max dimension as radius
        float radius = vessel.info.dimension_bow;
        radius = MAX(radius, vessel.info.dimension_stern);
        radius = MAX(radius, vessel.info.dimension_port);
        radius = MAX(radius, vessel.info.dimension_starboard);
        oaDb->queue_push(pos, vessel.last_update_ms, distance, radius, AP_OADatabase::OA_DbItem::Source::AIS, vessel.info.MMSI);
        return;
    }

    // With heading we can offset the location to be in the center of the vessel
    Vector2f offset {
        (vessel.info.dimension_bow - vessel.info.dimension_stern) * 0.5,
        (vessel.info.dimension_starboard - vessel.info.dimension_port) * 0.5
    };
    offset.rotate(cd_to_rad(vessel.info.heading));
    pos.xy() += offset;

    // Update distance for new position
    distance = (pos.xy() - current_pos).length();

    // Radius is now the largest average dimension
    const float radius = MAX(
        (vessel.info.dimension_bow + vessel.info.dimension_stern) * 0.5,
        (vessel.info.dimension_starboard + vessel.info.dimension_port) * 0.5
    );

    oaDb->queue_push(pos, vessel.last_update_ms, distance, radius, AP_OADatabase::OA_DbItem::Source::AIS, vessel.info.MMSI);
}
#endif

// Return true if location is valid
bool AP_AIS::check_location(int32_t lat, int32_t lng) const
{
    // Check for zero zero
    if (lat == 0 && lng == 0) {
        return false;
    }

    // Invalid lat is sent as 181 degrees and invalid lon as 91. Check both at in range
    return check_latlng(lat, lng);
}

// remove the given index from the AIVDM buffer and shift following elements up
void AP_AIS::buffer_shift(uint8_t i)
{
    for (uint8_t n = i;  n < (AIVDM_BUFFER_SIZE - 1); n++) {
        _AIVDM_buffer[n].ID = _AIVDM_buffer[n+1].ID;
        _AIVDM_buffer[n].num = _AIVDM_buffer[n+1].num;
        _AIVDM_buffer[n].total = _AIVDM_buffer[n+1].total;
        strncpy(_AIVDM_buffer[n].payload,_AIVDM_buffer[n+1].payload,AIVDM_PAYLOAD_SIZE);
    }
    _AIVDM_buffer[AIVDM_BUFFER_SIZE - 1].ID = 0;
    _AIVDM_buffer[AIVDM_BUFFER_SIZE - 1].num = 0;
    _AIVDM_buffer[AIVDM_BUFFER_SIZE - 1].total = 0;
    _AIVDM_buffer[AIVDM_BUFFER_SIZE - 1].payload[0] = 0;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Functions related to the vessel list

// find vessel index in existing list, if not then return new index if possible, returns true if index is valid
bool AP_AIS::get_vessel_index(uint32_t mmsi, uint16_t &index, int32_t lat, int32_t lon)
{
    const uint16_t list_size = _list.max_items();

    uint16_t empty = 0;
    bool found_empty = false;
    for (uint16_t i = 0; i < list_size; i++) {
        if (_list[i].info.MMSI == mmsi) {
            index = i;
            return true;
        }
        if (_list[i].last_update_ms == 0 && !found_empty) {
            found_empty = true;
            empty = i;
        }
    }

    // got through the list without a match
    if (found_empty) {
        index = empty;
        _list[index].info.MMSI = mmsi;
        return true;
    }

    // no space in the list
    if (list_size < _max_list) {
        // if we can try and expand
        if (_list.expand(1)) {
            index = list_size;
            _list[index].info.MMSI = mmsi;
            return true;
        }
    }

    // could not expand list, either because of memory or max list param
    // if we have a valid incoming location we can bump a further item from the list
    if (!check_location(lat, lon)) {
        return false;
    }

    Location current_loc;
    if (!AP::ahrs().get_location(current_loc)) {
        return false;
    }

    Location loc;
    float dist;
    float max_dist = 0;
    for (uint16_t i = 0; i < list_size; i++) {
        if (!check_location(_list[i].info.lat, _list[i].info.lon)) {
            // Remove vessel with invalid location
            index = i;
            clear_list_item(index);
            _list[index].info.MMSI = mmsi;
            return true;
        }
        loc.lat = _list[i].info.lat;
        loc.lng = _list[i].info.lon;
        dist = loc.get_distance(current_loc);
        if (dist > max_dist) {
            max_dist = dist;
            index = i;
        }
    }

    // find the current distance
    loc.lat = lat;
    loc.lng = lon;
    dist = loc.get_distance(current_loc);

    if (dist < max_dist) {
        clear_list_item(index);
        _list[index].info.MMSI = mmsi;
        return true;
    }

    return false;
}

void AP_AIS::clear_list_item(uint16_t index)
{
    if (index < _list.max_items()) {
        memset(&_list[index],0,sizeof(ais_vehicle_t));
    }
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Functions for decoding AIVDM payload messages

bool AP_AIS::payload_decode(const char *payload)
{
    // the message type is defined by the first character
    const uint8_t type = payload_char_decode(payload[0]);

    switch (type) {
        case 1: // Position Report Class A
        case 2: // Position Report Class A (Assigned schedule)
        case 3: // Position Report Class A (Response to interrogation)
            return decode_position_report(payload, type);
        case 4: // Base Station Report
            return decode_base_station_report(payload);
        case 5: // Static and Voyage Related Data
            return decode_static_and_voyage_data(payload);
        case 12: // Addressed Safety-Related Message
        case 14: // Safety-Related Broadcast Message
            return decode_safety_text(payload, type);
        case 18: // Standard Class B CS Position Report
        case 19: // Extended Class B Equipment Position Report
            return decode_class_b_position(payload, type);
        case 24: // Static Data Report (Class B)
            return decode_class_b_static(payload);

        default:
            return false;
    }
}

// Apply scale to lat lon felids, avoiding integer overflow
int32_t AP_AIS::scale_lat_lon(const int32_t val) const
{
    // This is 16.66666...
    const double scale_factor = (1.0 / 600000.0) * 1e7;

    // Because the scale factor is larger than 1 if we do this straight into the integer its
    // possible that the value would overflow causing a floating point error
    // That should never happen with correctly formatted NMEA, but can happen with bad data.
    const double ret = val * scale_factor;
    if (ret > INT32_MAX || ret < INT32_MIN) {
        // This is outside the range of valid lat/lon
        // This means that both the lat and lon will be ignored
        // If we just set to 0 the lat/lon pair might look valid
        return INT32_MAX;
    }
    return ret;
}

bool AP_AIS::decode_position_report(const char *payload, uint8_t type)
{
    if (strlen(payload) != 28) {
        return false;
    }

    uint8_t repeat     = get_bits(payload, 6, 7);
    uint32_t mmsi      = get_bits(payload, 8, 37);
    uint8_t nav        = get_bits(payload, 38, 41);
    int8_t rot  = get_bits_signed(payload, 42, 49);
    uint16_t sog       = get_bits(payload, 50, 59);
    bool pos_acc       = get_bits(payload, 60, 60);
    int32_t lon = scale_lat_lon(get_bits_signed(payload, 61, 88));
    int32_t lat = scale_lat_lon(get_bits_signed(payload, 89, 115));
    uint16_t cog       = get_bits(payload, 116, 127) * 10;  // convert from 0.1 deg to centi-deg
    uint16_t head      = get_bits(payload, 128, 136) * 100; // convert from deg to centi-deg
    uint8_t sec_utc    = get_bits(payload, 137, 142);
    uint8_t maneuver   = get_bits(payload, 143, 144);
    // 145 - 147: spare
    bool raim = get_bits(payload, 148, 148);
    uint32_t radio = get_bits(payload, 149, 167);

#if HAL_LOGGING_ENABLED
    // log the raw infomation
    if ((_log_options & AIS_OPTIONS_LOG_DECODED) != 0) {
        const struct log_AIS_msg1 pkt{
            LOG_PACKET_HEADER_INIT(LOG_AIS_MSG1),
            time_us      : AP_HAL::micros64(),
            type         : type,
            repeat       : repeat,
            mmsi         : mmsi,
            nav          : nav,
            rot          : rot,
            sog          : sog,
            pos_acc      : pos_acc,
            lon          : lon,
            lat          : lat,
            cog          : cog,
            head         : head,
            sec_utc      : sec_utc,
            maneuver     : maneuver,
            raim         : raim,
            radio        : radio
        };
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
    }
#else
    (void)repeat;
    (void)sec_utc;
    (void)maneuver;
    (void)raim;
    (void)radio;
#endif

    note_own(mmsi);

    uint16_t index;
    if (!get_vessel_index(mmsi, index, lat, lon)) {
        // no room in the vessel list
        return true;
    }

    // mask of flags that we update in this message
    const uint16_t mask = ~(AIS_FLAGS_POSITION_ACCURACY | AIS_FLAGS_VALID_COG | AIS_FLAGS_VALID_VELOCITY | AIS_FLAGS_VALID_TURN_RATE | AIS_FLAGS_TURN_RATE_SIGN_ONLY);
    uint16_t flags = _list[index].info.flags & mask; // clear all flags that will be updated

    // Position accuracy
    if (pos_acc) {
        flags |= AIS_FLAGS_POSITION_ACCURACY;
    }

    // Course over ground
    if (cog < 36000) {
        flags |= AIS_FLAGS_VALID_COG;
    } else {
        // zero for invalid
        cog = 0;
    }

    // Speed over ground
    uint16_t sog_cms = 0;
    if (sog < 1023) {
        flags |= AIS_FLAGS_VALID_VELOCITY;
        // Convert 0.1 knots to cm/s
        sog_cms = sog * 0.1 * KNOTS_TO_M_PER_SEC * 100.0;

        // More than 102.2 knots, don't know by how much
        if (sog == 1022) {
            flags |= AIS_FLAGS_HIGH_VELOCITY;
        }
    }

    // Rate of turn
    if (rot <= -128) {
        // Invalid
        rot = 0;

    } else {
        // Valid value
        flags |= AIS_FLAGS_VALID_TURN_RATE;
        const int8_t sign = rot > 0 ? 1 : -1;
        if (rot == 127 || rot == -127) {
            flags |= AIS_FLAGS_TURN_RATE_SIGN_ONLY;
            rot = sign;

        } else {
            // Apply expo formula and convert from deg per min to cdeg per second
            // constrain to avoid overflow, probably need to change the units or increase to int16
            rot = sign * MIN(sq(rot / 4.733) * (100.0 / 60.0), INT8_MAX - 1);
        }
    }

    _list[index].info.lat = lat; // int32_t [degE7] Latitude
    _list[index].info.lon = lon; // int32_t [degE7] Longitude
    _list[index].info.COG = cog; // uint16_t [cdeg] Course over ground
    _list[index].info.heading = head; // uint16_t [cdeg] True heading
    _list[index].info.velocity = sog_cms; // uint16_t [cm/s] Speed over ground
    _list[index].info.flags = flags; // uint16_t Bitmask to indicate various statuses including valid data fields
    _list[index].info.turn_rate = rot; // int8_t [cdeg/s] Turn rate
    _list[index].info.navigational_status = nav; // uint8_t Navigational status
    _list[index].last_update_ms = AP_HAL::millis();

#if AP_OADATABASE_ENABLED
    send_to_object_avoidance_database(_list[index]);
#endif

    return true;
}

bool AP_AIS::decode_base_station_report(const char *payload)
{
    if (strlen(payload) != 28) {
        return false;
    }

    uint8_t repeat     = get_bits(payload, 6, 7);
    uint32_t mmsi      = get_bits(payload, 8, 37);
    uint16_t year      = get_bits(payload, 38, 51);
    uint8_t month      = get_bits(payload, 52, 55);
    uint8_t day        = get_bits(payload, 56, 60);
    uint8_t hour       = get_bits(payload, 61, 65);
    uint8_t minute     = get_bits(payload, 66, 71);
    uint8_t second     = get_bits(payload, 72, 77);
    bool fix           = get_bits(payload, 78, 78);
    int32_t lon = scale_lat_lon(get_bits_signed(payload, 79, 106));
    int32_t lat = scale_lat_lon(get_bits_signed(payload, 107, 133));
    uint8_t epfd       = get_bits(payload, 134, 137);
    // 138 - 147: spare
    bool raim          = get_bits(payload, 148, 148);
    uint32_t radio     = get_bits(payload, 149, 167);

#if HAL_LOGGING_ENABLED
    // log the raw infomation
    if ((_log_options & AIS_OPTIONS_LOG_DECODED) != 0) {
        struct log_AIS_msg4 pkt {
            LOG_PACKET_HEADER_INIT(LOG_AIS_MSG4),
            time_us     : AP_HAL::micros64(),
            repeat      : repeat,
            mmsi        : mmsi,
            year        : year,
            month       : month,
            day         : day,
            hour        : hour,
            minute      : minute,
            second      : second,
            fix         : fix,
            lon         : lon,
            lat         : lat,
            epfd        : epfd,
            raim        : raim,
            radio       : radio
        };
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
    }
#else
    (void)repeat;
    (void)year;
    (void)month;
    (void)day;
    (void)hour;
    (void)minute;
    (void)second;
    (void)fix;
    (void)epfd;
    (void)raim;
    (void)radio;
#endif

    uint16_t index;
    if (!get_vessel_index(mmsi, index)) {
        return true;
    }

    _list[index].info.lat = lat; // int32_t [degE7] Latitude
    _list[index].info.lon = lon; // int32_t [degE7] Longitude
    _list[index].last_update_ms = AP_HAL::millis();

#if AP_OADATABASE_ENABLED
    send_to_object_avoidance_database(_list[index]);
#endif

    return true;
}

bool AP_AIS::decode_static_and_voyage_data(const char *payload)
{
    if (strlen(payload) != 71) {
        return false;
    }

    char call_sign[8];
    char name[21];
    char dest[21];

    uint8_t repeat      = get_bits(payload, 6, 7);
    uint32_t mmsi       = get_bits(payload, 8, 37);
    uint8_t ver         = get_bits(payload, 38, 39);
    uint32_t imo        = get_bits(payload, 40, 69);
               get_char(payload, call_sign, 70, 111);
                    get_char(payload, name, 112, 231);
    uint8_t vessel_type = get_bits(payload, 232, 239);
    uint16_t bow_dim    = get_bits(payload, 240, 248);
    uint16_t stern_dim  = get_bits(payload, 249, 257);
    uint8_t port_dim    = get_bits(payload, 258, 263);
    uint8_t star_dim    = get_bits(payload, 264, 269);
    uint8_t fix         = get_bits(payload, 270, 273);
    //uint8_t month     = get_bits(payload, 274, 277); // too much for a single log
    //uint8_t day       = get_bits(payload, 278, 282);
    //uint8_t hour      = get_bits(payload, 283, 287);
    //uint8_t minute    = get_bits(payload, 288, 293);
    uint8_t draught     = get_bits(payload, 294, 301);
                    get_char(payload, dest, 302, 421);
    bool dte            = get_bits(payload, 422, 422);
    // 423 - 426: spare

#if HAL_LOGGING_ENABLED
    // log the raw infomation
    if ((_log_options & AIS_OPTIONS_LOG_DECODED) != 0) {
        struct log_AIS_msg5 pkt {
            LOG_PACKET_HEADER_INIT(LOG_AIS_MSG5),
            time_us     : AP_HAL::micros64(),
            repeat      : repeat,
            mmsi        : mmsi,
            ver         : ver,
            imo         : imo,
            call_sign   : {},
            name        : {},
            vessel_type : vessel_type,
            bow_dim     : bow_dim,
            stern_dim   : stern_dim,
            port_dim    : port_dim,
            star_dim    : star_dim,
            fix         : fix,
            draught     : draught,
            dest        : {},
            dte         : dte
        };
        strncpy(pkt.call_sign, call_sign, sizeof(pkt.call_sign));
        strncpy(pkt.name, name, sizeof(pkt.name));
        strncpy(pkt.dest, dest, sizeof(pkt.dest));
        AP::logger().WriteBlock(&pkt, sizeof(pkt));
    }
#else
    (void)repeat;
    (void)ver;
    (void)imo;
    (void)fix;
    (void)draught;
    (void)dte;
#endif

    uint16_t index;
    if (!get_vessel_index(mmsi, index)) {
        return true;
    }

    // mask of flags that we receive in this message
    const uint16_t mask = ~(AIS_FLAGS_VALID_DIMENSIONS | AIS_FLAGS_LARGE_BOW_DIMENSION | AIS_FLAGS_LARGE_STERN_DIMENSION | AIS_FLAGS_LARGE_STARBOARD_DIMENSION | AIS_FLAGS_VALID_CALLSIGN | AIS_FLAGS_VALID_NAME);
    uint16_t flags = _list[index].info.flags & mask; // clear all flags that will be updated
    if (bow_dim != 0 && stern_dim != 0 && port_dim != 0 && star_dim != 0) {
        flags |= AIS_FLAGS_VALID_DIMENSIONS;
        if (bow_dim == 511) {
            flags |= AIS_FLAGS_LARGE_BOW_DIMENSION;
        }
        if (stern_dim == 511) {
            flags |= AIS_FLAGS_LARGE_STERN_DIMENSION;
        }
        if (port_dim == 63) {
            flags |= AIS_FLAGS_LARGE_PORT_DIMENSION;
        }
        if (star_dim == 63) {
            flags |= AIS_FLAGS_LARGE_STARBOARD_DIMENSION;
        }
    }
    if (strlen(call_sign) != 0) {
        flags |= AIS_FLAGS_VALID_CALLSIGN;
    }
    if (strlen(name) != 0) {
        flags |= AIS_FLAGS_VALID_NAME;
    }

    _list[index].info.dimension_bow = bow_dim; // uint16_t [m] Distance from lat/lon location to bow
    _list[index].info.dimension_stern = stern_dim; // uint16_t [m] Distance from lat/lon location to stern
    _list[index].info.flags = flags; // uint16_t Bitmask to indicate various statuses including valid data fields
    _list[index].info.type = vessel_type; // uint8_t Type of vessels
    _list[index].info.dimension_port = port_dim; // uint8_t [m] Distance from lat/lon location to port side
    _list[index].info.dimension_starboard = star_dim; // uint8_t [m] Distance from lat/lon location to starboard side
    memcpy(_list[index].info.callsign,call_sign,sizeof(_list[index].info.callsign)); // char The vessel callsign
    memcpy(_list[index].info.name,name,sizeof(_list[index].info.name)); // char The vessel name

    // note that the last contact time is not updated, this message does not provide a location for a valid vessel a location must be received

    return true;
}


//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Functions for decoding AIVDM payload bits

// decode bits to a char array
// remember our own MMSI from !AIVDO (excluded from avoidance and CPA)
void AP_AIS::note_own(uint32_t mmsi)
{
    if (!_decoding_own || mmsi == 0 || mmsi == _own_mmsi) {
        return;
    }
    _own_mmsi = mmsi;
    _srt.set_own_mmsi(mmsi);
    GCS_SEND_TEXT(MAV_SEVERITY_INFO, "AIS own MMSI %u", unsigned(mmsi));
}

// types 18 and 19: Class B position (19 adds name and ship type)
bool AP_AIS::decode_class_b_position(const char *payload, uint8_t type)
{
    const size_t len = strlen(payload);
    if ((type == 18 && len != 28) || (type == 19 && len != 52)) {
        return false;
    }

    const uint32_t mmsi  = get_bits(payload, 8, 37);
    const uint16_t sog   = get_bits(payload, 46, 55);
    const bool pos_acc   = get_bits(payload, 56, 56);
    const int32_t lon    = scale_lat_lon(get_bits_signed(payload, 57, 84));
    const int32_t lat    = scale_lat_lon(get_bits_signed(payload, 85, 111));
    uint16_t cog         = get_bits(payload, 112, 123) * 10;  // 0.1 deg to centi-deg
    const uint16_t head  = get_bits(payload, 124, 132) * 100; // deg to centi-deg (51100 = unknown)

    note_own(mmsi);

    uint16_t index;
    if (!get_vessel_index(mmsi, index, lat, lon)) {
        return true;
    }

    const uint16_t mask = ~(AIS_FLAGS_POSITION_ACCURACY | AIS_FLAGS_VALID_COG | AIS_FLAGS_VALID_VELOCITY | AIS_FLAGS_HIGH_VELOCITY);
    uint16_t flags = _list[index].info.flags & mask;
    if (pos_acc) {
        flags |= AIS_FLAGS_POSITION_ACCURACY;
    }
    if (cog < 36000) {
        flags |= AIS_FLAGS_VALID_COG;
    } else {
        cog = 0;
    }
    uint16_t sog_cms = 0;
    if (sog < 1023) {
        flags |= AIS_FLAGS_VALID_VELOCITY;
        sog_cms = sog * 0.1 * KNOTS_TO_M_PER_SEC * 100.0;
        if (sog == 1022) {
            flags |= AIS_FLAGS_HIGH_VELOCITY;
        }
    }

    if (type == 19) {
        char name[21];
        get_char(payload, name, 143, 262);
        if (strlen(name) != 0) {
            flags |= AIS_FLAGS_VALID_NAME;
            memcpy(_list[index].info.name, name, sizeof(_list[index].info.name));
        }
        _list[index].info.type = get_bits(payload, 263, 270);
    }

    _list[index].info.lat = lat;
    _list[index].info.lon = lon;
    _list[index].info.COG = cog;
    _list[index].info.heading = head;
    _list[index].info.velocity = sog_cms;
    _list[index].info.flags = flags;
    _list[index].info.turn_rate = 0;
    _list[index].info.navigational_status = 15;  // not defined for Class B
    _list[index].last_update_ms = AP_HAL::millis();

#if AP_OADATABASE_ENABLED
    send_to_object_avoidance_database(_list[index]);
#endif
    return true;
}

// type 24: Class B static data, part A (name) or part B (ship type, callsign)
bool AP_AIS::decode_class_b_static(const char *payload)
{
    const size_t len = strlen(payload);
    if (len != 27 && len != 28) {
        return false;
    }
    const uint32_t mmsi = get_bits(payload, 8, 37);
    const uint8_t part  = get_bits(payload, 38, 39);

    uint16_t index;
    if (!get_vessel_index(mmsi, index)) {
        return true;
    }
    if (part == 0) {
        char name[21];
        get_char(payload, name, 40, 159);
        if (strlen(name) != 0) {
            _list[index].info.flags |= AIS_FLAGS_VALID_NAME;
            memcpy(_list[index].info.name, name, sizeof(_list[index].info.name));
        }
    } else if (part == 1 && len == 28) {
        char call_sign[8];
        _list[index].info.type = get_bits(payload, 40, 47);
        get_char(payload, call_sign, 90, 131);
        if (strlen(call_sign) != 0) {
            _list[index].info.flags |= AIS_FLAGS_VALID_CALLSIGN;
            memcpy(_list[index].info.callsign, call_sign, sizeof(_list[index].info.callsign));
        }
    } else {
        return false;
    }
    return true;
}

// types 12 and 14: safety-related text, reported as STATUSTEXT (50 characters each)
bool AP_AIS::decode_safety_text(const char *payload, uint8_t type)
{
    const uint16_t bits = strlen(payload) * 6;
    const uint16_t text_start = (type == 12) ? 72 : 40;
    if (bits < text_start + 6) {
        return false;
    }
    const uint32_t mmsi = get_bits(payload, 8, 37);
    const uint32_t dest = (type == 12) ? get_bits(payload, 40, 69) : 0;
    uint16_t chars = (bits - text_start) / 6;
    chars = MIN(chars, 156U);
    char text[157];
    get_char(payload, text, text_start, text_start + chars * 6 - 1);
    if (strlen(text) == 0) {
        return true;
    }
    // the same message repeated (re-broadcast, or heard again) is reported once per 5 minutes
    uint32_t hash = 2166136261U ^ mmsi;
    for (const char *c = text; *c; c++) {
        hash = (hash ^ uint8_t(*c)) * 16777619U;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (hash == _last_safety_hash && now_ms - _last_safety_ms < 300000) {
        return true;
    }
    _last_safety_hash = hash;
    _last_safety_ms = now_ms;
    char prefix[32];
    if (type == 12) {
        hal.util->snprintf(prefix, sizeof(prefix), "AIS msg %u>%u: ", unsigned(mmsi), unsigned(dest));
    } else {
        hal.util->snprintf(prefix, sizeof(prefix), "AIS msg %u: ", unsigned(mmsi));
    }
    // the prefix, then the text in pieces that fit a STATUSTEXT (50 characters)
    const size_t total = strlen(text);
    size_t off = MIN(size_t(50) - strlen(prefix), total);
    char piece[51];
    memcpy(piece, text, off);
    piece[off] = 0;
    GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s%s", prefix, piece);
    while (off < total) {
        const size_t n = MIN(size_t(50), total - off);
        memcpy(piece, text + off, n);
        piece[n] = 0;
        GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "%s", piece);
        off += n;
    }
    return true;
}

// worst (nearest) closest point of approach over tracked vessels, from our own
// position and velocity (flat earth, like interface-ais)
void AP_AIS::evaluate_cpa(uint32_t now_ms)
{
    if (now_ms - _last_cpa_eval_ms < 10000) {
        return;
    }
    _last_cpa_eval_ms = now_ms;

    const AP_AHRS &ahrs = AP::ahrs();
    Location own;
    if (!ahrs.get_location(own)) {
        return;
    }
    const Vector2f own_vel = ahrs.groundspeed_vector();  // m/s north, east
    const uint32_t stale_ms = MAX(uint32_t(_time_out.get()), 1U) * 1000U;

    bool found = false;
    float worst_cpa_m = 0;
    float worst_tcpa_s = 0;
    uint32_t worst_mmsi = 0;
    for (uint16_t i = 0; i < _list.max_items(); i++) {
        const ais_vehicle_t &v = _list[i];
        if (v.last_update_ms == 0 || now_ms - v.last_update_ms > stale_ms) {
            continue;
        }
        if (v.info.MMSI == _own_mmsi || !check_location(v.info.lat, v.info.lon)) {
            continue;
        }
        Location target;
        target.lat = v.info.lat;
        target.lng = v.info.lon;
        const Vector2f rel = own.get_distance_NE(target);  // m
        Vector2f tgt_vel;
        if ((v.info.flags & AIS_FLAGS_VALID_VELOCITY) && (v.info.flags & AIS_FLAGS_VALID_COG)) {
            const float speed = v.info.velocity * 0.01f;
            const float cog = radians(v.info.COG * 0.01f);
            tgt_vel = Vector2f(speed * cosf(cog), speed * sinf(cog));
        }
        const Vector2f dv = tgt_vel - own_vel;
        const float dv_sq = dv.length_squared();
        const float range = rel.length();
        float cpa = range;
        float tcpa = 0;
        if (dv_sq > 1e-6f) {
            tcpa = -(rel * dv) / dv_sq;
            if (tcpa >= 0) {
                cpa = (rel + dv * tcpa).length();
            }
        }
        if (!found || cpa < worst_cpa_m) {
            found = true;
            worst_cpa_m = cpa;
            worst_tcpa_s = tcpa;
            worst_mmsi = v.info.MMSI;
        }
    }
    if (found) {
        _cpa.mmsi = worst_mmsi;
        _cpa.cpa_nm = worst_cpa_m / 1852.0f;
        _cpa.tcpa_min = worst_tcpa_s / 60.0f;
        _cpa.computed_ms = now_ms;
    }
}

// AIS_CPA_WORST, Sedna dialect (id 12109), sent without generated headers
void AP_AIS::send_cpa(mavlink_channel_t chan)
{
    static constexpr uint32_t ID = 12109;
    static constexpr uint8_t LEN = 20;
    static constexpr uint8_t CRC_EXTRA = 91;
    const uint32_t now_ms = AP_HAL::millis();
    if (_cpa.computed_ms == 0 || now_ms - _cpa.computed_ms > 30000 || chan >= MAVLINK_COMM_NUM_BUFFERS) {
        return;
    }
    if (now_ms - _last_cpa_send_ms[chan] < 10000 ||
        comm_get_txspace(chan) < GCS_MAVLINK::packet_overhead_chan(chan) + LEN) {
        return;
    }
    _last_cpa_send_ms[chan] = now_ms;
    uint64_t utc_usec = 0;
    const uint64_t time_unix_ms = AP::rtc().get_utc_usec(utc_usec) ? utc_usec / 1000U : 0;
    uint8_t buf[LEN];
    memcpy(&buf[0], &time_unix_ms, 8);
    memcpy(&buf[8], &_cpa.mmsi, 4);
    memcpy(&buf[12], &_cpa.cpa_nm, 4);
    memcpy(&buf[16], &_cpa.tcpa_min, 4);
    _mav_finalize_message_chan_send(chan, ID, (const char *)buf, LEN, LEN, CRC_EXTRA);
}

void AP_AIS::get_char(const char *payload, char *array, uint16_t low, uint16_t high)
{
    bool found_char = false;
    uint8_t length = ((high - low) + 1)/6;
    for (uint8_t i = length; i > 0; i--) {
        uint8_t ascii = get_bits(payload, low + (i-1)*6, (low + (i*6)) - 1);
        if (ascii < 32) {
            ascii += 64;
        }
        if (ascii == 64 || (ascii == 32 && !found_char)) { // '@' marks end of string, remove trailing spaces
            array[i-1] = 0;
        } else {
            found_char = true;
            array[i-1] = ascii;
        }
    }
    array[length] = 0; // always null terminate
}

// read the specified bits from the char array each char giving 6 bits
uint32_t AP_AIS::get_bits(const char *payload, uint16_t low, uint16_t high)
{
    uint8_t char_low = low / 6;
    uint8_t bit_low = low % 6;

    uint8_t char_high = high / 6;
    uint8_t bit_high = (high % 6) + 1;

    uint32_t val = 0;
    for (uint8_t index = 0; index <= char_high - char_low; index++) {
        uint8_t value = payload_char_decode(payload[char_low + index]);
        uint8_t mask = 0b111111;
        if (index == 0) {
            mask = mask >> bit_low;
        }
        value &= mask;
        if (index == char_high - char_low) {
            value = value >> (6 - bit_high);
            val = val << bit_high;
        } else {
            val = val << 6;
        }

        val |= value;
    }

    return val;
}

// read the specified bits from the char array each char giving 6 bits
// As the values are a arbitrary length the sign bit is in the wrong place for standard length variables
int32_t AP_AIS::get_bits_signed(const char *payload, uint16_t low, uint16_t high)
{
    uint32_t value = get_bits(payload, low, high);
    if (get_bits(payload, low, low)) { // check sign bit
        // negative number
        return value | (UINT32_MAX << (high - low));
    }
    return value;
}

// Convert payload chars to bits
uint8_t AP_AIS::payload_char_decode(const char c)
{
    uint8_t value = c;
    value -= 48;
    if (value > 40) {
        value -= 8;
    }
    return value;
}

//////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Functions for decoding and logging AIVDM NMEA sentence

#if HAL_LOGGING_ENABLED
// log a raw AIVDM a message
void AP_AIS::log_raw(const AIVDM *msg)
{
    struct log_AIS_raw pkt{
        LOG_PACKET_HEADER_INIT(LOG_AIS_RAW_MSG),
        time_us      : AP_HAL::micros64(),
        num          : msg->num,
        total        : msg->total,
        ID           : msg->ID,
        payload      : {}
    };
    memcpy(pkt.payload, msg->payload, sizeof(pkt.payload));
    AP::logger().WriteBlock(&pkt, sizeof(pkt));
}
#endif

// add a single character to the buffer and attempt to decode
// returns true if a complete sentence was successfully decoded
bool AP_AIS::decode(char c)
{
    switch (c) {
    case ',':
        // end of a term, add to checksum
        _checksum ^= c;
        FALLTHROUGH;
    case '\r':
    case '\n':
    case '*':
    {
        if (_sentence_done) {
            return false;
        }

        // null terminate and decode latest term
        _term[_term_offset] = 0;
        bool valid_sentence = decode_latest_term();

        // move onto next term
        _term_number++;
        _term_offset = 0;
        _term_is_checksum = (c == '*');
        return valid_sentence;
    }

    case '!': // sentence begin
        _sentence_valid = false;
        _term_number = 0;
        _term_offset = 0;
        _checksum = 0;
        _term_is_checksum = false;
        _sentence_done = false;
        return false;
    }

    // ordinary characters are added to term
    if (_term_offset < sizeof(_term) - 1) {
        _term[_term_offset++] = c;
    }
    if (!_term_is_checksum) {
        _checksum ^= c;
    }

    return false;
}

// decode the most recently consumed term
// returns true if new sentence has just passed checksum test and is validated
bool AP_AIS::decode_latest_term()
{
    // handle the last term in a message
    if (_term_is_checksum) {
        _sentence_done = true;
        uint8_t checksum = 16 * char_to_hex(_term[0]) + char_to_hex(_term[1]);
        return ((checksum == _checksum) && _sentence_valid);
    }

    // the first term determines the sentence type
    if (_term_number == 0) {
        if (strcmp(_term, "AIVDM") == 0) {
            // we found the sentence type for AIS
            _sentence_valid = true;
            _incoming.own = false;
        } else if (strcmp(_term, "AIVDO") == 0) {
            // our own transceiver's report
            _sentence_valid = true;
            _incoming.own = true;
        }
        return false;
    }

    // if this is not the sentence we want then wait for another
    if (!_sentence_valid) {
        return false;
    }

    switch (_term_number) {
        case 1:
            _incoming.total = strtol(_term, NULL, 10);
            break;

        case 2:
            _incoming.num = strtol(_term, NULL, 10);
            break;

        case 3:
            _incoming.ID = 0;
            if (strlen(_term) > 0) {
                _incoming.ID = strtol(_term, NULL, 10);
             } else if (_incoming.num != 1 || _incoming.total != 1) {
                // only allow no ID if this is a single part message
                _sentence_valid = false;
            }
            break;

        // case 4, chanel, either A or B, discarded

        case 5:
            if (strlen(_term) == 0) {
                _sentence_valid = false;
            } else {
                strcpy(_incoming.payload,_term);
            }
            break;

        //case 5, number of fill bits, discarded
    }
    return false;
}

// get singleton instance
AP_AIS *AP_AIS::get_singleton() {
    return _singleton;
}

#else
// Dummy methods are required to allow functionality to be enabled for Rover.
// It is not possible to compile in or out the full code based on vehicle type due to limitations
// of the handling of `APM_BUILD_TYPE` define.
// These dummy methods minimise flash cost in that case.

const AP_Param::GroupInfo AP_AIS::var_info[] = { AP_GROUPEND };
AP_AIS::AP_AIS() {};

bool AP_AIS::enabled() const { return false; }

void AP_AIS::init() {};
void AP_AIS::update() {};
void AP_AIS::send(mavlink_channel_t chan) {};

AP_AIS *AP_AIS::get_singleton() { return nullptr; }

#endif // AP_AIS_DUMMY_METHODS_ENABLED

AP_AIS *AP_AIS::_singleton;

#endif  // AP_AIS_ENABLED
